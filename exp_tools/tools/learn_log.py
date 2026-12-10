#!/usr/bin/env python3
"""[1207_학습1] 실행 결과 1개를 CSV 한 줄로 기록한다 (파라미터, 랩타임, 충돌, 완주, 연산 시간, 조향 진동, PF 불안정).

사용: python3 learn_log.py <csv> <run_dir> [--stage s1] [--param name=value ...]
  --param 은 이 실행에서 바꾼 파라미터 (CSV 의 params 열에 그대로 남김)

판단(스윕 중단, 학습 점수)에 쓰는 열은 GT 를 쓰지 않는다:
  streak/laps/best/hits  race_manager 채점기 결과 (평가 채점과 같은 출처)
  calc_*/overrun_pct     노드가 잰 제어 주기 계산 시간
  steer_flips_per100     조향 명령 변화 방향이 바뀐 횟수 / 제어 100 스텝 (불감대 0.002 rad)
  pf_jumps               PF 추정 위치(est_x, est_y)가 한 주기에 0.5 m 넘게 바뀐 횟수
'_gt' 로 끝나는 열(위치 오차, 레이스라인 이탈)은 시뮬레이터 GT 로 계산한 진단용이며 판단에 쓰지 않는다.
"""
import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "analysis"))
from summarize import summarize  # noqa: E402

COLS = ["stage", "run", "params", "obs", "seed", "end", "streak", "laps", "best", "clean_mean", "hits", "obs_hits",
        "wall_hits", "calc_mean", "calc_p95", "calc_max", "overrun_pct", "steer_flips_per100", "steer_absmax",
        "pf_jumps", "speed_max", "loc_mean_gt", "loc_max_gt", "d_absmax_gt"]


def trace_metrics(run):
    out = {}
    path = os.path.join(run, "trace.csv")
    if not os.path.exists(path):
        return out
    rows = list(csv.DictReader(open(path)))
    steer, calc, spd, dabs = [], [], [], []
    jumps, prev, t_move = 0, None, None
    for r in rows:
        try:
            st, c, sp, d, v = (float(r[k]) for k in ("steer_cmd", "calc_ms", "speed_cmd", "d", "v"))
        except (ValueError, KeyError):
            continue
        if st == st:
            steer.append(st)
        calc.append(c)
        if sp == sp:
            spd.append(sp)
        if t_move is None and v > 0.5:
            t_move = float(r["t"])
        if d == d and t_move is not None and float(r["t"]) > t_move + 2.0:  # skip merging from the start pose
            dabs.append(abs(d))
        try:
            e = (float(r["est_x"]), float(r["est_y"]))
            if prev is not None and math.hypot(e[0] - prev[0], e[1] - prev[1]) > 0.5:
                jumps += 1
            prev = e
        except (ValueError, KeyError):
            pass
    flips, last_dir = 0, 0
    for a, b in zip(steer, steer[1:]):
        dlt = b - a
        if abs(dlt) < 0.002:
            continue
        d = 1 if dlt > 0 else -1
        if last_dir and d != last_dir:
            flips += 1
        last_dir = d
    calc = [c for c in calc if c == c]
    out["steer_flips_per100"] = 100.0 * flips / max(1, len(steer))
    out["steer_absmax"] = max((abs(s) for s in steer), default=float("nan"))
    out["calc_max"] = max(calc) if calc else float("nan")
    out["pf_jumps"] = jumps
    out["speed_max"] = max(spd) if spd else float("nan")
    out["d_absmax_gt"] = max(dabs) if dabs else float("nan")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("run")
    ap.add_argument("--stage", default="")
    ap.add_argument("--param", action="append", default=[])
    a = ap.parse_args()
    s = summarize(a.run)
    s.update(trace_metrics(a.run))
    s["stage"] = a.stage
    s["params"] = " ".join(a.param)
    s["overrun_pct"] = s.get("overrun%")
    s["loc_mean_gt"], s["loc_max_gt"] = s.get("loc_mean"), s.get("loc_max")
    cfg = os.path.join(a.run, "config.txt")
    if os.path.exists(cfg):
        for tok in open(cfg).read().split():
            k, _, v = tok.partition("=")
            if k in ("obs", "seed"):
                s[k] = v
    new = not os.path.exists(a.csv)
    os.makedirs(os.path.dirname(os.path.abspath(a.csv)), exist_ok=True)
    with open(a.csv, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(COLS)
        w.writerow([("%.3f" % s[k]) if isinstance(s.get(k), float) else s.get(k, "") for k in COLS])
    print(" ".join(f"{k}={s.get(k)}" for k in ("run", "end", "streak", "best", "hits", "steer_flips_per100", "pf_jumps", "calc_p95")))


if __name__ == "__main__":
    main()
