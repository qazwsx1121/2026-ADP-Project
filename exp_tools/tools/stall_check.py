#!/usr/bin/env python3
"""[12/11] 정지 감지 (run_exp.sh stall=<초>): trace.csv 의 마지막 <초> 동안 차(시뮬 위치)가 0.10 m 도 못 움직였으면
종료 코드 0 과 한 줄 설명을 내고, 아니면 1. 출발 후 10 s 동안은 보지 않음. 위치는 기록·판정용으로만 씀 (주행에는 안 씀).
사용: stall_check.py <trace.csv> <초>"""
import csv
import math
import sys
from collections import deque

path, win = sys.argv[1], float(sys.argv[2])
rows = deque(maxlen=4000)  # 40 Hz x 100 s
with open(path, newline="") as f:
    for r in csv.DictReader(f):
        try:
            rows.append((float(r["t"]), float(r["x"]), float(r["y"]), r.get("s", "")))
        except (KeyError, ValueError):
            continue
if not rows or rows[-1][0] < 10.0 + win:
    sys.exit(1)
t_end, x_end, y_end, s_end = rows[-1]
recent = [p for p in rows if p[0] >= t_end - win]
if recent[0][0] > t_end - win + 0.5:  # 기록이 모자람
    sys.exit(1)
if max(math.hypot(x - x_end, y - y_end) for _, x, y, _ in recent) < 0.10:
    print(f"stalled {win:.0f} s without 0.10 m of movement at t={t_end:.1f}s s={s_end}")
    sys.exit(0)
sys.exit(1)
