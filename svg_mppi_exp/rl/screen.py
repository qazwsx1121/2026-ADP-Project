#!/usr/bin/env python3
"""[1208_v2] 개발용 빠른 선별(screening): 학습용 병렬 시뮬레이션 인스턴스(sim_instance, ROS_DOMAIN_ID 40+i)에서
고정 설정·고정 정책으로 10바퀴 에피소드를 반복해, 바퀴당 충돌률과 랩 시간을 잰다.

평가(run_exp.sh)와 다른 점: 인스턴스를 병렬로 돌리고, 충돌하면 /initialpose 로 출발 자세에 다시 놓는다(학습 환경과 같음).
그래서 후보를 고르는 데만 쓰고, 최종 비교는 run_exp.sh(실제 평가 조건)로 한다. 정책·설정 값은 바꾸지 않는다(온라인 학습 없음).
F1Tenth Gym, race_manager, 제공 launch 파일은 그대로 실행한다.

  bash svg_mppi_exp/rl/run.sh screen.py --name S_base --params configs/rl/rl_base_g1.yaml --mode none --minutes 60
  --set guide.w_side=300 --set reference_sdf.reference_speed_scale=1.1   (설정 파일 값 덮어쓰기, 여러 번)
  --mode none: action 을 보내지 않는다 -> 노드가 설정 파일 값으로 주행 (rl.enable 의 fallback)
  --mode rule | sac --policy <npz> [--fix 1]

출력 (svg_mppi_exp/rl_runs/screen/<name>/): episodes.csv (에피소드별 바퀴 수·끝난 이유·충돌 위치 s·평균 랩), params.yaml
"""
import argparse
import csv
import multiprocessing as mp
import os
import queue
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "svg_mppi", "scripts"))
OBS_CYCLE = [1, 3, 5]


def make_params(base, sets, out):
    cfg = yaml.safe_load(open(base))
    root = cfg["svg_mppi"]["ros__parameters"]
    for kv in sets:
        k, v = kv.split("=", 1)
        node = root
        keys = k.split(".")
        for kk in keys[:-1]:
            node = node.setdefault(kk, {})
        if keys[-1] not in node:  # parameter not in the file (e.g. new [1210] guide.* doubles): numbers as float
            val = yaml.safe_load(v)
            node[keys[-1]] = float(val) if isinstance(val, int) and not isinstance(val, bool) else val
            continue
        old = node[keys[-1]]
        node[keys[-1]] = type(old)(yaml.safe_load(v)) if not isinstance(old, bool) else bool(yaml.safe_load(v))
    root.setdefault("rl", {})["enable"] = True  # reset/obs interface; without actions the node runs the file values
    with open(out, "w") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    return out


def action_fn(args):
    from rl_policy import NumpyActor, rule_action
    lo = [0.70, 0.15, 0.5]
    hi = [1.05, 0.25, 3.0]
    dflt = [1.0, 0.15, 1.0]
    fix = {int(k): 2.0 * (dflt[int(k)] - lo[int(k)]) / (hi[int(k)] - lo[int(k)]) - 1.0 for k in args.fix.split(",") if k}
    if args.mode == "none":
        return None
    actor = NumpyActor(args.policy) if args.mode == "sac" else None

    def f(feat):
        a = actor.act(feat, deterministic=True) if actor else rule_action(feat)
        a = np.clip(np.nan_to_num(a, nan=0.0), -1.0, 1.0)
        for k, v in fix.items():
            if k < len(a):
                a[k] = v
        return a
    return f


def actor_main(idx, args, q_out, stop):
    import traceback
    from ros_link import RosLink
    from sim_instance import SimInstance
    from episode_env import EpisodeEnv

    out = os.path.join(args.out, f"actor_{idx}")
    domain = 40 + idx
    inst = SimInstance(domain, out, args.params_out, cpus=None, log=lambda m: q_out.put(("log", f"[a{idx}] {m}")))
    link = None
    pol = action_fn(args)
    try:
        k_cfg = 0
        def cfg(k):
            return OBS_CYCLE[(idx + k) % len(OBS_CYCLE)], args.seed + idx * 1000 + k
        n_obs, seed = cfg(k_cfg)
        inst.start_base()
        inst.init_pf()
        inst.start_race(n_obs, seed)
        inst.start_mppi(omp_passive=True)
        link = RosLink(domain)
        env = EpisodeEnv(link, laps=args.laps, max_steps=args.max_steps)
        q_out.put(("log", f"[a{idx}] up (domain {domain})"))
        ep = 0
        while not stop.is_set():
            if ep > 0 and ep % args.switch_every == 0:
                k_cfg += 1
                n_obs, seed = cfg(k_cfg)
                inst.stop("race")
                inst.start_race(n_obs, seed)
            o = env.reset()
            lap_marks, s_last, inf = [], 0.0, {}
            v_sum = 0.0
            while True:
                a = pol(o) if pol else np.zeros(0)
                if pol is None:  # nothing to send: just advance one observation (node runs the file values)
                    seq = env.o["seq"]
                    if not env.released:
                        link.hold(False)
                        env.released = True
                    a = None
                if a is not None:
                    o, r, term, trunc, inf = env.step(a)
                else:
                    o, r, term, trunc, inf = env_step_passive(env, link, seq)
                v_sum += inf.get("speed_cmd", 0.0)
                k = int(env.progress // env.L)
                if k > len(lap_marks):
                    lap_marks.append(env.steps)
                if term or trunc:
                    break
            laps = env.progress / env.L
            early = inf.get("coll") is not None and env.steps <= 10
            lt = np.diff([0] + lap_marks) * 0.1 if lap_marks else []
            q_out.put(("ep", dict(actor=idx, ep=ep, obs=n_obs, seed=seed, steps=env.steps, laps=round(laps, 3),
                                  full_laps=int(laps + 1e-6), end=inf.get("why") or ("trunc" if trunc else ""),
                                  coll=inf.get("coll") or "", crash_s=round(inf.get("s", float("nan")), 2) if inf.get("coll") else "",
                                  early=int(early), error=inf.get("error", ""),
                                  lap_mean=round(float(np.mean(lt[1:])), 2) if len(lt) > 1 else "",
                                  lap_best=round(float(np.min(lt[1:])), 2) if len(lt) > 1 else "",
                                  v_cmd=round(v_sum / max(1, env.steps), 2),
                                  overruns=int(inf.get("overruns", 0)))))
            ep += 1
    except Exception:  # noqa: BLE001
        q_out.put(("log", f"[a{idx}] crashed:\n{traceback.format_exc()}"))
    finally:
        try:
            if link:
                link.hold(True)
                link.close()
        except Exception:  # noqa: BLE001
            pass
        inst.stop_all()
        q_out.put(("dead", idx))
        q_out.cancel_join_thread()


def env_step_passive(env, link, seq):
    """EpisodeEnv.step without sending an action (same termination rules)."""
    R = env.R
    o2 = link.wait_obs(lambda o: o["seq"] > seq, env.step_timeout)
    if o2 is None:
        link.hold(True)
        return env.o["feat"].copy(), 0.0, False, True, dict(error="obs timeout", coll=None)
    inf = o2["info"]
    ds = 0.0 if inf["pf_jumps"] > 0 else float(np.clip(inf["ds"], R.ds_lo, R.ds_hi))
    env.progress += ds
    env.hist.append(ds)
    env.steps += 1
    terminated, why = False, ""
    if link.coll is not None:
        terminated, why = True, link.coll
    elif len(env.hist) == env.hist.maxlen and sum(env.hist) < R.stuck_min:
        terminated, why = True, "stuck"
    truncated = not terminated and (env.progress >= env.laps * env.L or env.steps >= env.max_steps)
    if terminated or truncated:
        link.hold(True)
    env.o = o2
    return o2["feat"].copy(), 0.0, terminated, truncated, dict(inf, coll=link.coll, why=why)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--params", required=True)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--mode", choices=["none", "rule", "sac"], default="none")
    ap.add_argument("--policy", default="")
    ap.add_argument("--fix", default="")
    ap.add_argument("--actors", type=int, default=2)
    ap.add_argument("--minutes", type=float, default=60)
    ap.add_argument("--laps", type=int, default=10)
    ap.add_argument("--max-steps", type=int, default=2400)
    ap.add_argument("--switch-every", type=int, default=2)
    ap.add_argument("--seed", type=int, default=70000)
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    args.out = os.path.abspath(args.out or os.path.join(HERE, "..", "rl_runs", "screen", args.name))
    os.makedirs(args.out, exist_ok=True)
    args.params_out = make_params(os.path.abspath(args.params), args.set, os.path.join(args.out, "params.yaml"))
    with open(os.path.join(args.out, "args.txt"), "a") as f:
        f.write(" ".join(sys.argv) + "\n")
    ctx = mp.get_context("spawn")
    q_out, stop = ctx.Queue(), ctx.Event()
    procs = [ctx.Process(target=actor_main, args=(i, args, q_out, stop)) for i in range(args.actors)]
    for p in procs:
        p.start()
        time.sleep(3)
    ep_csv = os.path.join(args.out, "episodes.csv")
    fh, w = None, None
    dead, t0 = set(), time.time()
    tot = dict(laps=0.0, crash=0, ep=0)
    try:
        while len(dead) < args.actors and any(p.is_alive() for p in procs) or not q_out.empty():
            # (an actor's last "dead" message can be lost: cancel_join_thread -> also stop when all actors exited)
            if time.time() - t0 > args.minutes * 60 and not stop.is_set():
                stop.set()
                print(f"[screen] time up, finishing running episodes", flush=True)
            try:
                kind, val = q_out.get(timeout=5)
            except queue.Empty:
                continue
            if kind == "log":
                print(val, flush=True)
            elif kind == "dead":
                dead.add(val)
            elif kind == "ep":
                if fh is None:
                    fh = open(ep_csv, "a", newline="")
                    w = csv.DictWriter(fh, fieldnames=list(val))
                    if fh.tell() == 0:
                        w.writeheader()
                w.writerow(val)
                fh.flush()
                if not val["early"] and not val["error"]:
                    tot["ep"] += 1
                    tot["laps"] += val["laps"]
                    tot["crash"] += int(bool(val["coll"]))
                print(f"[screen {time.time() - t0:6.0f}s] a{val['actor']} obs{val['obs']} laps {val['laps']:.2f} end={val['end']} "
                      f"s={val['crash_s']} lap_mean={val['lap_mean']} | total {tot['ep']} ep, {tot['laps']:.1f} laps, "
                      f"{tot['crash']} crashes ({tot['crash'] / max(tot['laps'], 1e-9) * 100:.2f}/100 laps)", flush=True)
    finally:
        stop.set()
        for p in procs:
            p.join(timeout=60)
        if fh:
            fh.close()


if __name__ == "__main__":
    main()
