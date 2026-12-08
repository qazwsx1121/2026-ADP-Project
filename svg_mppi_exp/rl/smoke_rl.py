#!/usr/bin/env python3
"""[1208_v2] RL 경로 smoke test (인스턴스 1 개): 관측 주기·값 범위, action 반영(속도·반경·충돌 배율), fallback,
에피소드 리셋 시간과 초기화, 보상 계산을 실제로 돌려 확인한다. 결과: <out>/smoke.txt

  python3 smoke_rl.py --out <dir> [--obs 3] [--seed 7100]
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from ros_link import RosLink  # noqa: E402  (also puts svg_mppi/scripts on sys.path)
from rl_policy import FEAT_KEYS, FLAG_FALLBACK  # noqa: E402
from sim_instance import SimInstance  # noqa: E402
from episode_env import EpisodeEnv  # noqa: E402

LO, HI = np.array([0.70, 0.15, 0.5]), np.array([1.05, 0.25, 3.0])


def a_of(phys):
    return 2 * (np.asarray(phys) - LO) / (HI - LO) - 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--obs", type=int, default=3)
    ap.add_argument("--seed", type=int, default=7100)
    ap.add_argument("--params", default=os.path.join(HERE, "..", "configs", "rl", "rl_base.yaml"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rep = open(os.path.join(a.out, "smoke.txt"), "w")

    def say(*x):
        s = " ".join(str(v) for v in x)
        print(s, flush=True)
        rep.write(s + "\n")
        rep.flush()

    inst = SimInstance(60, a.out, os.path.abspath(a.params))
    link = None
    try:
        inst.start_base()
        inst.init_pf()
        inst.start_race(a.obs, a.seed)
        inst.start_mppi(omp_passive=True)
        say("startup", {k: round(v - inst.timeline["t0"], 1) for k, v in inst.timeline.items()})
        link = RosLink(60, "rl_smoke")
        env = EpisodeEnv(link, laps=20, max_steps=10 ** 6)

        # 1. obs rate while holding
        link.hold(True)
        time.sleep(1.0)
        n0, t0 = link.obs_n, time.time()
        time.sleep(3.0)
        say(f"1. /mppi/rl_obs rate (holding): {(link.obs_n - n0) / (time.time() - t0):.2f} Hz")

        # 2. reset timing (3x)
        for k in range(3):
            o = env.reset()
            say(f"2. reset {k}: {env.reset_s}  reset_count={link.obs['reset_count']}  v_feat={o[0]:.3f}  flags={link.obs['flags']}")

        def drive(fn, secs, label):
            t_end, rows, rew = time.time() + secs, [], []
            while time.time() < t_end:
                feat, r, term, trunc, inf = env.step(fn())
                rows.append((feat, inf))
                rew.append(r)
                if term or trunc:
                    say(f"   [{label}] episode ended: {inf.get('why') or inf.get('error')} -> reset")
                    env.reset()
            return rows, rew

        # 3. default action (= config values) 15 s: feature ranges, action/obs alignment, reward
        dflt = a_of([1.0, 0.15, 1.0])
        rows, rew = drive(lambda: dflt, 15, "default")
        F = np.array([r[0] for r in rows])
        say(f"3. default action {np.round(dflt, 3).tolist()} for 15 s: {len(rows)} steps, "
            f"applied_ok {np.mean([r[1]['applied_ok'] for r in rows]):.3f}, lag p95 {np.percentile([r[1]['lag'] for r in rows], 95) * 1e3:.0f} ms, "
            f"dseq>1 {sum(r[1]['dseq'] > 1 for r in rows)}")
        for i, k in enumerate(FEAT_KEYS):
            say(f"   feat {k:13s} min {F[:, i].min():+.3f} mean {F[:, i].mean():+.3f} max {F[:, i].max():+.3f}")
        ds = np.array([r[1]["ds"] for r in rows])
        say(f"   reward/step mean {np.mean(rew):+.3f}; ds mean {ds.mean():.3f} m (= {ds.mean() * 10:.2f} m/s), "
            f"progress {env.progress:.1f} m; calc_max {max(r[1]['calc_max'] for r in rows):.1f} ms; overruns {sum(r[1]['overruns'] for r in rows)}")

        # 4. dynamic parameters reach the controller (info echoes the applied physical values)
        for label, phys in (("speed 0.70", [0.70, 0.15, 1.0]), ("speed 1.05", [1.05, 0.15, 1.0]),
                            ("radius 0.25", [1.0, 0.25, 1.0]), ("collision x3", [1.0, 0.15, 3.0]), ("back to default", [1.0, 0.15, 1.0])):
            rows, _ = drive(lambda p=phys: a_of(p), 3.0, label)
            last = rows[-1][1]
            sp = [r[1]["speed_cmd"] for r in rows[-10:]]
            say(f"4. {label:15s}: applied speed x{last['speed_mult']:.3f} radius {last['radius']:.3f} m collision x{last['cw']:.2f}; "
                f"speed cmd (last 1 s) {np.mean(sp):.2f} m/s")

        # 5. fallback: stop sending actions (policy failure) -> config values within timeout + rate limit
        drive(lambda: a_of([0.70, 0.25, 3.0]), 2.0, "pre-fallback")
        t0 = time.time()
        seq0 = link.obs["seq"]
        link.hold(False)
        hist = []
        while time.time() - t0 < 2.0:
            o = link.wait_obs(lambda o: o["seq"] > seq0, 0.5)
            if o is None:
                break
            seq0 = o["seq"]
            hist.append((time.time() - t0, bool(o["flags"] & FLAG_FALLBACK), o["info"]["speed_mult"], o["info"]["radius"], o["info"]["cw"]))
        first_fb = next((h[0] for h in hist if h[1]), None)
        say(f"5. fallback: first fallback flag after {first_fb if first_fb is None else round(first_fb, 2)} s; "
            f"values at 2 s: speed x{hist[-1][2]:.3f} radius {hist[-1][3]:.3f} cw x{hist[-1][4]:.2f}")
        # 6. NaN action -> immediate fallback
        env.o = link.obs
        link.send_action(link.obs["seq"], [float("nan")])
        o = link.wait_obs(lambda o: o["seq"] > env.o["seq"] + 1, 1.0)
        say(f"6. NaN action: fallback flag {bool(o['flags'] & FLAG_FALLBACK) if o else None}")
        env.reset()
        say("smoke test done")
    finally:
        if link:
            link.hold(True)
            link.close()
        inst.stop_all()
        rep.close()


if __name__ == "__main__":
    main()
