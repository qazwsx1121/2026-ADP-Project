#!/usr/bin/env python3
"""[1207_학습1] 1단계: 장애물 0개에서 reference_speed_scale 을 올려 가며 안정적으로 완주하는 최고 배율을 찾는다.

실제 속도 = IQP 레이스라인 속도 x global_limit(0.50, speed_scaler) x reference_speed_scale(이 노드), max_speed 로 상한.
global_limit 은 제공 스택 파일이라 그대로 두고 reference_speed_scale 만 바꾼다 (2.0 = 레이스라인 속도 100%).

평가 규정: eval=1 (자동 복구 없음), init_source=map (출발 자세 = 시뮬 설정의 출발점 sx, sy, stheta), pose=pf.
배율마다 reps 번 돌려 모두 통과해야 다음 배율로 간다. 통과 = 3바퀴 완주 + 충돌 0 + PF 위치 튐 0 + 주기 초과 < 1%
+ 조향 진동 < 첫 배율의 1.5배. 실패하면 그 위는 돌리지 않고, 마지막 통과 배율과 실패 배율 사이를 step 으로 나눠 찾는다.

사용 (컨테이너): python3 speed_sweep.py --base <svg_mppi yaml> --csv <out.csv>
"""
import argparse
import csv
import glob
import os
import re
import subprocess

EXP = os.path.expanduser("~/shared_dir/svg_mppi_exp")
START = dict(init_x="0.5", init_y="1.25", init_yaw="-0.7")  # stack_master/config/SIM/sim.yaml sx, sy, stheta


def make_cfg(base, scale, out_dir):
    s = open(base).read()
    s, n = re.subn(r"(reference_speed_scale:\s*)[0-9.]+", rf"\g<1>{scale:.2f}", s)
    if n != 1:
        raise SystemExit("reference_speed_scale not found exactly once")
    path = os.path.join(out_dir, f"learn1_s1_scale{scale:.2f}.yaml")
    open(path, "w").write(s)
    return path


def run_one(tag, cfg, a):
    args = ["bash", os.path.join(EXP, "tools/run_exp.sh"), tag, "eval=1", "dur=180", f"maxlaps={a.laps}",
            "obs=0", f"seed={a.seed}", "pose=pf", "init_source=map", f"params={cfg}"] + [f"{k}={v}" for k, v in START.items()]
    subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    run = sorted(glob.glob(os.path.join(EXP, "runs", f"*_{tag}")))[-1]
    subprocess.run(["python3", os.path.join(EXP, "tools/learn_log.py"), a.csv, run, "--stage", "s1_speed",
                    "--param", f"reference_sdf.reference_speed_scale={tag.split('_x')[1]}"], check=True)
    with open(a.csv) as f:
        return list(csv.DictReader(f))[-1]


def ok(row, flips_ref, laps):
    f = lambda k: float(row[k]) if row[k] not in ("", "nan") else float("nan")
    reasons = []
    if int(row["streak"] or 0) < laps:
        reasons.append(f"streak {row['streak']}/{laps} ({row['end']})")
    if int(row["hits"] or 0) > 0:
        reasons.append(f"hits {row['hits']}")
    if int(row["pf_jumps"] or 0) > 0:
        reasons.append(f"pf_jumps {row['pf_jumps']}")
    if f("overrun_pct") >= 1.0:
        reasons.append(f"overrun {row['overrun_pct']}%")
    if flips_ref and f("steer_flips_per100") >= 1.5 * flips_ref:
        reasons.append(f"flips {row['steer_flips_per100']} >= 1.5x {flips_ref:.1f}")
    return reasons


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--csv", required=True)
    ap.add_argument("--scales", default="1.0 1.2 1.4 1.6 1.8 2.0")
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--reps", type=int, default=2)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--seed", type=int, default=2026)
    a = ap.parse_args()
    gen = os.path.join(EXP, "configs/generated")
    os.makedirs(gen, exist_ok=True)
    flips_ref = None
    state = {"pass": None, "fail": None}

    def test(scale):
        nonlocal flips_ref
        cfg = make_cfg(a.base, scale, gen)
        for r in range(1, a.reps + 1):
            row = run_one(f"L1s1_r{r}_x{scale:.2f}", cfg, a)
            reasons = ok(row, flips_ref, a.laps)
            print(f"scale {scale:.2f} rep {r}: best={row['best']} mean={row['clean_mean']} streak={row['streak']} "
                  f"flips={row['steer_flips_per100']} calc_p95={row['calc_p95']} -> {'PASS' if not reasons else 'FAIL ' + ', '.join(reasons)}",
                  flush=True)
            if flips_ref is None and not reasons:
                flips_ref = float(row["steer_flips_per100"])
            if reasons:
                return False
        return True

    for s in [float(x) for x in a.scales.split()]:
        if test(s):
            state["pass"] = s
        else:
            state["fail"] = s
            break
    if state["fail"] is not None and state["pass"] is not None:
        s = state["pass"] + a.step
        while s < state["fail"] - 1e-6:
            if test(round(s, 2)):
                state["pass"] = round(s, 2)
                s += a.step
            else:
                state["fail"] = round(s, 2)
                break
    print(f"=== stage 1 result: highest stable scale = {state['pass']}  (first failing = {state['fail']})", flush=True)


if __name__ == "__main__":
    main()
