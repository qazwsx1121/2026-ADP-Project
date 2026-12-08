#!/usr/bin/env python3
"""[1208_v2] 학습 곡선: rl_runs/<name>/episodes.csv -> curves.png, curves.csv (transition 1만 개 구간별 요약)

  python3 train_curves.py rl_runs/D1 [--speed 0.70 1.05]

학습 중 주행은 탐색 action(확률적 정책)이다. 평가 성능은 compare_report.py(결정적 정책, 평가 조건)로 본다.
"""
import argparse
import csv
import json
import os

import numpy as np

INK, INK2, GRID, BLUE = "#1f1f1f", "#6b6b6b", "#e6e6e6", "#257de0"
CRASH = ("wall", "obstacle", "car")


def roll(x, n):
    x = np.asarray(x, float)
    if len(x) < n:
        return x
    c = np.cumsum(np.insert(x, 0, 0.0))
    out = np.empty_like(x)
    out[n - 1:] = (c[n:] - c[:-n]) / n
    out[:n - 1] = [x[:i + 1].mean() for i in range(n - 1)]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--speed", nargs=2, type=float, default=[0.70, 1.05])
    ap.add_argument("--window", type=int, default=20)
    a = ap.parse_args()
    eps = list(csv.DictReader(open(os.path.join(a.run, "episodes.csv"))))
    eps.sort(key=lambda r: float(r["t"]))
    steps = np.array([int(r["steps"]) for r in eps])
    x = np.cumsum(steps) / 1000.0
    ret = np.array([float(r["ret"]) for r in eps])
    laps = np.array([float(r["laps"]) for r in eps])
    crash = np.array([r["end"].split(":")[0] in CRASH or r["end"] in CRASH for r in eps], float)
    a0 = np.array([json.loads(r["a_mean"])[0] for r in eps])
    lo, hi = a.speed
    mult = lo + (a0 + 1) / 2 * (hi - lo)
    pol = np.array([int(r["policy"]) for r in eps])

    # per-10k-transition table
    rows, edge = [], 0
    for k in range(int(np.ceil(x[-1] / 10))):
        m = (x > k * 10) & (x <= (k + 1) * 10)
        if m.sum() == 0:
            continue
        rows.append(dict(k_trans=f"{k * 10}-{(k + 1) * 10}", episodes=int(m.sum()), policy_frac=round(pol[m].mean(), 2),
                         ret_mean=round(ret[m].mean(), 1), laps_mean=round(laps[m].mean(), 2), crash_rate=round(crash[m].mean(), 3),
                         speed_mult_mean=round(mult[m].mean(), 3)))
    with open(os.path.join(a.run, "curves.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(2, 2, figsize=(10, 6), sharex=True)
    n = a.window
    panels = ((ret, f"episode return (rolling {n})"), (laps, "laps per episode (max 3)"),
              (crash, f"crash rate (rolling {n} episodes)"), (mult, "mean speed multiplier in episode"))
    on = x[np.argmax(pol > 0)] if pol.any() else None
    for p, (y, title) in zip(ax.flat, panels):
        p.plot(x, y, ".", ms=2.5, color="#b6d5f8")
        p.plot(x, roll(y, n), color=BLUE, lw=2)
        if on is not None:
            p.axvline(on, color=INK2, lw=0.8, ls="--")
        p.set_title(title, fontsize=9, color=INK, loc="left")
        p.grid(color=GRID, lw=0.6)
        p.set_axisbelow(True)
    if on is not None:
        ax.flat[0].text(on, ax.flat[0].get_ylim()[1], " policy on (random before)", fontsize=7, color=INK2, va="top")
    for p in ax[1]:
        p.set_xlabel("transitions [x1000]  (0.1 s each)")
    fig.suptitle(os.path.basename(os.path.normpath(a.run)) + ": training episodes (stochastic policy)", fontsize=10, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(os.path.join(a.run, "curves.png"), dpi=130)
    print("wrote", os.path.join(a.run, "curves.png"))


if __name__ == "__main__":
    main()
