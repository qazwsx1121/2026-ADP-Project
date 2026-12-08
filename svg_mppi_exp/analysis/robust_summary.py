#!/usr/bin/env python3
"""[12/08] 안정성 우선 평가 요약: 설정 x 장애물 수별 10랩 완주율과 세부 지표.

사용: python3 robust_summary.py <tag> [<tag> ...] [--runs <runs 폴더>] [--seeds 2026 7 ...] [--csv out.csv]
  run 폴더 이름: *_<tag>_o<장애물 수>_s<seed>  (run_exp.sh eval=1 로 실행한 것)
  같은 (tag, 장애물 수, seed) 가 여러 번이면 모두 포함(반복 실행).

지표 (run 마다 계산 후 묶음 별로 합산)
  success   : 충돌 없이 10랩 완주한 run 비율 (핵심 지표)
  streak    : 첫 충돌 전 완주 랩 수 (평균 / 최소), 첫 충돌 랩 = streak
  crash     : 충돌 유형 (wall / obstacle)
  t10       : 10랩 완주 소요 시간 [s] (성공 run 만)
  lap       : best / median / mean / worst / sd [s] (충돌 랩 제외)
  clr_obs   : 장애물과의 최소 여유 [m] (시뮬레이터 판정 상자(라이다 중심 0.33 x 0.2032 m) 와 장애물 정사각형 0.3 m 사이, 회전 무시 근사)
  clr_wall  : 벽과의 최소 여유 [m] (판정 상자 둘레 점들의 정적 지도 거리)
  harsh     : 급조향(25 ms 사이 |d steer| > 0.08 rad) / 급감속(0.1 s 구간 실제 감속 > 4 m/s^2, 시작 횟수), 100 m 당
  pf        : 위치 오차 평균 / p95 [m] (/car_state/odom vs GT, 수신 시각 기준)
  calc      : 계산 시간 평균 / p95 / p99 [ms], 25 ms 초과 횟수
"""
import argparse
import csv
import glob
import json
import math
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
MAP_DIR = os.path.join(ROOT, "stack_master", "maps", "berlin")

LIDAR_X = 0.27            # simulator: lidar 0.27 m ahead of base_link, collision box centered on it
HALF_L = (0.15875 + 0.17145) / 2.0  # (lf + lr) / 2
HALF_W = 0.2032 / 2.0     # sim_params.yaml width
OBS_HALF = 0.15           # obstacle_size 0.3


def load_wall_dist():
    import yaml
    from PIL import Image
    from scipy import ndimage
    meta = yaml.safe_load(open(os.path.join(MAP_DIR, "berlin.yaml")))
    img = np.array(Image.open(os.path.join(MAP_DIR, meta["image"])).convert("L")).astype(float) / 255.0
    occ = (1.0 - img) > meta.get("occupied_thresh", 0.65)
    dist = ndimage.distance_transform_edt(~occ) * meta["resolution"]
    return dist[::-1], meta["resolution"], meta["origin"][0], meta["origin"][1]


WALL = None


def wall_at(px, py):
    dist, res, ox, oy = WALL
    c = np.clip(((px - ox) / res).astype(int), 0, dist.shape[1] - 1)
    r = np.clip(((py - oy) / res).astype(int), 0, dist.shape[0] - 1)
    return dist[r, c]


def box_points(x, y, yaw, n=5):
    """points on the collision box outline for each pose (N,) -> (N, M)"""
    cx, cy = x + LIDAR_X * np.cos(yaw), y + LIDAR_X * np.sin(yaw)
    us = np.linspace(-HALF_L, HALF_L, n)
    vs = np.linspace(-HALF_W, HALF_W, 3)
    pts = [(u, v) for u in us for v in (-HALF_W, HALF_W)] + [(u, v) for u in (-HALF_L, HALF_L) for v in vs]
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    U = np.array([p[0] for p in pts])[None, :]
    V = np.array([p[1] for p in pts])[None, :]
    return cx[:, None] + c * U - s * V, cy[:, None] + s * U + c * V


def run_metrics(d):
    m = {"run": os.path.basename(d)}
    js = sorted(glob.glob(os.path.join(d, "race_result_*.json")))
    if not js or not os.path.exists(os.path.join(d, "trace.csv")):
        return None
    r = json.load(open(js[-1]))
    stop = open(os.path.join(d, "STOP")).read().strip() if os.path.exists(os.path.join(d, "STOP")) else ""
    crash = re.match(r"(\w+) collision", stop)
    laps = [l for l in r["laps"] if not l["partial"]]
    clean = [l["time"] for l in laps if not l["total"]]
    m["laps"] = r["laps_completed"]
    m["crash"] = crash.group(1) if crash else ""
    m["streak"] = min(r["laps_completed"], 10)
    m["success"] = int(not crash and r["laps_completed"] >= 10)
    m["t10"] = sum(l["time"] for l in laps[:10]) if m["success"] else math.nan
    m["laps_t"] = clean
    rows = list(csv.DictReader(open(os.path.join(d, "trace.csv"))))

    def col(k):
        return np.array([float(x[k]) if x[k] not in ("", "nan") else math.nan for x in rows])

    t, x, y, yaw, v = col("t"), col("x"), col("y"), col("yaw"), col("v")
    steer, calc, loc = col("steer_cmd"), col("calc_ms"), col("loc_err")
    moving = v > 0.3
    # obstacle / wall clearance with the judge box
    bx, by = box_points(x, y, yaw)
    wall = wall_at(bx, by).min(axis=1)
    m["clr_wall"] = float(np.nanmin(wall[moving])) if moving.any() else math.nan
    ev = [e for e in csv.DictReader(open(os.path.join(d, "events.csv"))) if e["event"] == "obstacles"]
    ts = [float(e["t"]) for e in ev] + [1e9]
    clr = []
    for i, e in enumerate(ev):
        w = (t >= ts[i]) & (t < ts[i + 1]) & moving
        if not w.any():
            continue
        for o in e["info"].split(";"):
            ox, oy = map(float, o.split(",")[:2])
            dd = np.hypot(bx[w] - ox, by[w] - oy).min()
            clr.append(dd - OBS_HALF)
    m["clr_obs"] = float(min(clr)) if clr else math.nan
    # harsh steering / braking per 100 m
    dist = np.nansum(v[1:] * np.diff(t))
    ds = np.abs(np.diff(steer))
    k = 4  # 0.1 s window: GT speed differences over 25 ms are noisy
    acc = (v[k:] - v[:-k]) / np.maximum(t[k:] - t[:-k], 1e-3)
    brake = (acc < -4.0) & moving[k:]
    m["harsh_steer"] = float(np.nansum(ds > 0.08) / max(dist, 1) * 100)
    m["harsh_brake"] = float(np.sum(brake[1:] & ~brake[:-1]) / max(dist, 1) * 100)  # count onsets
    m["pf_mean"] = float(np.nanmean(loc[moving]))
    m["pf_p95"] = float(np.nanpercentile(loc[moving], 95))
    c = calc[~np.isnan(calc)]
    m["calc_mean"], m["calc_p95"], m["calc_p99"] = float(c.mean()), float(np.percentile(c, 95)), float(np.percentile(c, 99))
    m["overrun"] = int(np.sum(c > 25.0))
    return m


def main():
    global WALL
    ap = argparse.ArgumentParser()
    ap.add_argument("tags", nargs="+")
    ap.add_argument("--runs", default=os.path.join(ROOT, "svg_mppi_exp", "runs"))
    ap.add_argument("--seeds", nargs="*", default=None)
    ap.add_argument("--obs", nargs="*", default=None)
    ap.add_argument("--csv", default="")
    ap.add_argument("--per-run", action="store_true")
    a = ap.parse_args()
    WALL = load_wall_dist()
    allrows = []
    hdr = ("tag | obs | runs | success | streak mean/min | crash w/o | t10 mean | lap best/med/mean/worst/sd | "
           "clr_obs min/med | clr_wall min/med | harsh steer/brake per100m | pf mean/p95 | calc mean/p95/p99 | overrun")
    print(hdr)
    for tag in a.tags:
        groups = {}
        for d in sorted(glob.glob(os.path.join(a.runs, f"*_{tag}_o*_s*"))):
            mm = re.search(r"_o(\d+)_s(\d+)$", d)
            if not mm or (a.seeds and mm.group(2) not in a.seeds) or (a.obs and mm.group(1) not in a.obs):
                continue
            r = run_metrics(d)
            if r is None:
                continue
            r["tag"], r["obs"], r["seed"] = tag, int(mm.group(1)), mm.group(2)
            groups.setdefault(r["obs"], []).append(r)
            allrows.append(r)
        for o in sorted(groups):
            g = groups[o]
            laps = [x for r in g for x in r["laps_t"]]
            st = [r["streak"] for r in g]
            f = lambda k: np.array([r[k] for r in g], dtype=float)
            lapstr = (f"{min(laps):.2f}/{np.median(laps):.2f}/{np.mean(laps):.2f}/{max(laps):.2f}/{np.std(laps):.2f}"
                      if laps else "-")
            print(f"{tag} | {o} | {len(g)} | {sum(r['success'] for r in g)}/{len(g)} | {np.mean(st):.1f}/{min(st)} | "
                  f"{sum(r['crash']=='wall' for r in g)}/{sum(r['crash']=='obstacle' for r in g)} | "
                  f"{np.nanmean(f('t10')) if np.any(~np.isnan(f('t10'))) else float('nan'):.1f} | {lapstr} | "
                  f"{np.nanmin(f('clr_obs')):.2f}/{np.nanmedian(f('clr_obs')):.2f} | {np.nanmin(f('clr_wall')):.2f}/{np.nanmedian(f('clr_wall')):.2f} | "
                  f"{np.mean(f('harsh_steer')):.1f}/{np.mean(f('harsh_brake')):.1f} | {np.mean(f('pf_mean')):.3f}/{np.mean(f('pf_p95')):.3f} | "
                  f"{np.mean(f('calc_mean')):.1f}/{np.mean(f('calc_p95')):.1f}/{np.mean(f('calc_p99')):.1f} | {int(f('overrun').sum())}")
            if a.per_run:
                for r in g:
                    print(f"    s{r['seed']}: streak={r['streak']} crash={r['crash'] or '-'} best={min(r['laps_t']) if r['laps_t'] else float('nan'):.2f} "
                          f"clr_obs={r['clr_obs']:.2f} clr_wall={r['clr_wall']:.2f}  {r['run']}")
    if a.csv:
        keys = [k for k in allrows[0] if k != "laps_t"] if allrows else []
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(allrows)


if __name__ == "__main__":
    main()
