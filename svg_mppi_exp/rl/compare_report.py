#!/usr/bin/env python3
"""[1208_v2] 비교 실험 요약: learn_grid.py CSV(평가 조건 run_exp.sh eval=1)를 설정(cfg) x 장애물 수로 묶어 표와 그림으로 만든다.

  python3 compare_report.py --csv a.csv [b.csv ...] --order A B C D E --out <dir> [--title "..."]

출력: <dir>/summary.csv (설정 x 장애물 수, 그리고 obs=all 합계), <dir>/summary.md, <dir>/compare.png
지표: 완주 run 수(10바퀴), 연속 랩(첫 충돌 전), 충돌(장애물/벽), 최고 랩, 완주 랩 평균(clean_mean), 조향 방향 전환/100 스텝,
      연산 p95, 주기 초과율, pf 튐. 미완주 run 의 짧은 시간은 랩타임에 넣지 않는다 (learn_log 의 best/clean_mean 은 완주 랩만).
streak 는 summarize.py 정의(충돌 랩 또는 partial 랩에서 끊김). streak_nv 는 채점기 teleport 무효(partial)를 끊김으로 보지 않고
충돌 랩에서만 끊는다: 평가 run(eval=1)은 사람이 차를 옮기지 않으므로 teleport 는 채점기 쪽 GT 수신 누락이다(계획 문서 12절).
"""
import argparse
import csv
import glob
import json
import os
from collections import defaultdict

import numpy as np

# validated default categorical order (dataviz reference palette, light mode): colour follows the configuration, not its rank
SLOTS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"


def fnum(x):
    try:
        v = float(x)
        return v if np.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def scorer_extra(run_dir):
    """(streak_nv, teleports) from the scorer's race_result json, or ("", "") if the run has none."""
    js = sorted(glob.glob(os.path.join(run_dir, "race_result_*.json")))
    if not js:
        return "", ""
    r = json.load(open(js[-1]))
    n = 0
    for lap in r.get("laps", []):
        if lap["total"]:
            break
        n += 1
    return min(n, 10), len(r.get("teleports", []))


def load(paths, runs_dir):
    rows = []
    for p in paths:
        for r in csv.DictReader(open(p)):
            tok = r["params"].split()
            r["cfg"] = tok[0].split("=", 1)[1] if tok and tok[0].startswith("cfg=") else r["params"]
            r["streak_nv"], r["teleports"] = scorer_extra(os.path.join(runs_dir, r["run"]))
            rows.append(r)
    return rows


def agg(rs):
    f = lambda k: [v for v in (fnum(r[k]) for r in rs) if v is not None]  # noqa: E731
    mean = lambda k: round(float(np.mean(f(k))), 3) if f(k) else ""  # noqa: E731
    streak, nv = f("streak"), f("streak_nv")
    return dict(runs=len(rs), completed=sum(r["end"] == "laps" for r in rs),
                streak_mean=round(float(np.mean(streak)), 2) if streak else "", streak_min=int(min(streak)) if streak else "",
                streak_nv_mean=round(float(np.mean(nv)), 2) if nv else "", teleports=int(sum(f("teleports"))),
                streak_sum=int(sum(streak)), obs_hits=int(sum(f("obs_hits"))), wall_hits=int(sum(f("wall_hits"))),
                best=round(min(f("best")), 3) if f("best") else "", clean_mean=mean("clean_mean"),
                flips_per100=mean("steer_flips_per100"), calc_p95=mean("calc_p95"),
                calc_max=round(max(f("calc_max")), 1) if f("calc_max") else "", overrun_pct=mean("overrun_pct"),
                pf_jumps=int(sum(f("pf_jumps"))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", nargs="+", required=True)
    ap.add_argument("--order", nargs="*", default=None, help="설정 이름 순서 (색도 이 순서로 고정)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--title", default="")
    ap.add_argument("--runs", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "runs"),
                    help="run 폴더들이 있는 곳 (race_result json)")
    a = ap.parse_args()
    rows = load(a.csv, a.runs)
    cfgs = a.order or sorted({r["cfg"] for r in rows})
    obs_list = sorted({int(r["obs"]) for r in rows})
    os.makedirs(a.out, exist_ok=True)

    table = []
    for c in cfgs:
        rc = [r for r in rows if r["cfg"] == c]
        for o in obs_list + ["all"]:
            rs = rc if o == "all" else [r for r in rc if int(r["obs"]) == o]
            if rs:
                table.append(dict(cfg=c, obs=o, seeds=" ".join(sorted({r["seed"] for r in rs})), **agg(rs)))
    keys = list(table[0].keys())
    with open(os.path.join(a.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(table)
    show = ["cfg", "obs", "runs", "completed", "streak_mean", "streak_min", "streak_nv_mean", "teleports", "obs_hits", "wall_hits", "best", "clean_mean",
            "flips_per100", "calc_p95", "overrun_pct", "pf_jumps"]
    md = ["| " + " | ".join(show) + " |", "|" + "---|" * len(show)]
    md += ["| " + " | ".join(str(t[k]) for k in show) + " |" for t in table]
    open(os.path.join(a.out, "summary.md"), "w").write((f"### {a.title}\n\n" if a.title else "") + "\n".join(md) + "\n")
    print("\n".join(md))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False})
    # colour follows the configuration across figures: the comparison set keeps fixed slots, other names take the free ones in order
    fixed = {n: SLOTS[i] for i, n in enumerate(["A", "B", "Bk", "C", "D", "E2", "E3"])}
    free = [x for x in SLOTS if x not in {fixed[c] for c in cfgs if c in fixed}]
    col = {c: fixed[c] if c in fixed else free.pop(0) for c in cfgs}
    get = lambda c, o, k: next((t[k] for t in table if t["cfg"] == c and t["obs"] == o), "")  # noqa: E731
    fig, ax = plt.subplots(2, 2, figsize=(10, 6.4))
    groups = obs_list + ["all"]
    wbar = 0.8 / len(cfgs)
    for panel, (k, label, lab_vals) in zip(ax.flat[:2], (("streak_nv_mean", "mean consecutive laps before first collision (max 10; scorer voids not counted)", True),
                                                       ("clean_mean", "mean lap time of completed laps [s]", False))):
        for i, c in enumerate(cfgs):
            xs = np.arange(len(groups)) + (i - (len(cfgs) - 1) / 2) * wbar
            ys = [fnum(get(c, g, k)) for g in groups]
            bars = panel.bar(xs, [y if y is not None else 0 for y in ys], wbar, color=col[c], edgecolor="white", linewidth=1.0, label=c)
            if lab_vals:
                for b, y, g in zip(bars, ys, groups):
                    if y is not None and (len(cfgs) <= 4 or g == "all"):  # many configs: label only the overall group
                        panel.text(b.get_x() + b.get_width() / 2, y + 0.15, f"{y:.1f}", ha="center", va="bottom", fontsize=7, color=INK2)
        panel.set_xticks(range(len(groups)), [f"obs {g}" for g in groups])
        panel.set_title(label, fontsize=9, color=INK, loc="left")
        panel.grid(axis="y", color=GRID, linewidth=0.6)
        panel.set_axisbelow(True)
        if k == "clean_mean":
            vals = [fnum(t[k]) for t in table if fnum(t[k]) is not None]
            if vals:
                panel.set_ylim(min(vals) - 0.5, max(vals) + 0.3)
    for panel, (k, label) in zip(ax.flat[2:], (("flips_per100", "steering direction flips per 100 control steps (all obs)"),
                                               ("calc_p95", "solver time p95 [ms] (all obs; period 25 ms)"))):
        ys = [fnum(get(c, "all", k)) or 0 for c in cfgs]
        bars = panel.bar(range(len(cfgs)), ys, 0.6, color=[col[c] for c in cfgs], edgecolor="white", linewidth=1.0)
        for b, y in zip(bars, ys):
            panel.text(b.get_x() + b.get_width() / 2, y, f"{y:.1f}", ha="center", va="bottom", fontsize=7, color=INK2)
        long_names = max(len(c) for c in cfgs) > 5
        panel.set_xticks(range(len(cfgs)), cfgs, rotation=15 if long_names else 0, ha="right" if long_names else "center")
        panel.set_title(label, fontsize=9, color=INK, loc="left")
        panel.grid(axis="y", color=GRID, linewidth=0.6)
        panel.set_axisbelow(True)
    ax.flat[0].legend(frameon=False, ncol=len(cfgs), fontsize=8, loc="lower left", bbox_to_anchor=(0, 1.08))
    if a.title:
        fig.suptitle(a.title, fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "compare.png"), dpi=130)
    print("wrote", os.path.join(a.out, "compare.png"))


if __name__ == "__main__":
    main()
