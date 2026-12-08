#!/usr/bin/env python3
"""[1208_v2] 병렬 시뮬레이션 처리량 측정: 인스턴스 N 개를 동시에 돌려 실제 주행 시간, 시뮬레이터 실시간 비율,
제어 연산 시간, CPU 사용률, 주행 결과를 비교한다 (학습 환경 결정용, 평가 환경과 무관).

  python3 bench_parallel.py --n 1 2 4 --drive 120 --obs 3 --out <dir> [--pin]

인스턴스 i 는 ROS_DOMAIN_ID = 20 + i, 장애물 seed = 7000 + i. 충돌하면 exp_monitor 가 차를 옮겨 계속 달리게 한다
(recover=true, 측정용). 결과: <out>/bench.csv 와 인스턴스별 폴더.
"""
import argparse
import csv
import glob
import json
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
from sim_instance import EXP, SimInstance, cmdline, cpu_ticks  # noqa: E402
from learn_log import trace_metrics  # noqa: E402

HZ = os.sysconf("SC_CLK_TCK")


def sys_busy():
    with open("/proc/stat") as f:
        v = [int(x) for x in f.readline().split()[1:]]
    idle = v[3] + v[4]
    return sum(v) - idle, sum(v)


def proc_name(c):
    for k in ("svg_mppi_node", "gym_bridge", "particle_filter", "ekf_node", "exp_monitor", "scorer", "obstacle_spawner",
              "frenet_odom", "global_trajectory", "speed_scaler", "global_parameter", "robot_state_publisher", "scan_rate",
              "ros2 launch", "map_server", "tf2"):
        if k in c:
            return k
    return c.split(" ")[0][-40:]


def pin_set(i, n):
    # 8 physical cores, logical i and i+8 are siblings. n instances share them evenly.
    per = 8 // n
    cores = list(range(i * per, (i + 1) * per))
    return ",".join(str(c) for c in cores + [c + 8 for c in cores])


def run_n(n, a, out_root):
    insts = []
    for i in range(n):
        d = os.path.join(out_root, f"N{n}{'p' if a.pin else ''}{'w' if a.omp_passive else ''}_i{i}")
        insts.append(SimInstance(20 + i, d, a.params, cpus=pin_set(i, n) if a.pin else None))
    errs = []

    def up(si, i):
        try:
            si.start_base()
            si.init_pf()
            si.start_monitor(recover=True)
            si.start_race(a.obs, 7000 + i)
            si.start_mppi(omp_passive=a.omp_passive)
        except Exception as e:  # noqa: BLE001
            errs.append(f"{si.domain}: {e}")

    t0 = time.time()
    th = [threading.Thread(target=up, args=(si, i)) for i, si in enumerate(insts)]
    [t.start() for t in th]
    [t.join() for t in th]
    t_up = time.time() - t0
    if errs:
        print("startup errors:", errs, flush=True)
    # scan rate probe (sim real-time factor: gym publishes /scan every 10 ms tick)
    for si in insts:
        si.start("scanrate", f"python3 {EXP}/rl/scan_rate.py {a.drive * 0.5:.0f} {si.out}/scan_rate.txt")
    b0, tot0 = sys_busy()
    c0 = [cpu_ticks(si.pids()) for si in insts]
    p0 = {q: cpu_ticks([q]) for si in insts for q in si.pids()}
    w0 = time.time()
    time.sleep(a.drive)
    w = time.time() - w0
    b1, tot1 = sys_busy()
    c1 = [cpu_ticks(si.pids()) for si in insts]
    per = {}
    for q, t in p0.items():
        name = proc_name(cmdline(q))
        per[name] = per.get(name, 0.0) + (cpu_ticks([q]) - t) / HZ / w / n
    print("per-process cores (mean per instance):", {k: round(v, 2) for k, v in sorted(per.items(), key=lambda kv: -kv[1]) if v > 0.02}, flush=True)
    rows = []
    for i, si in enumerate(insts):
        si.stop_all()
    for i, si in enumerate(insts):
        m = trace_metrics(si.out)
        calc = []
        try:
            for r in csv.DictReader(open(os.path.join(si.out, "trace.csv"))):
                try:
                    calc.append(float(r["calc_ms"]))
                except ValueError:
                    pass
        except OSError:
            pass
        calc = [c for c in calc if c == c]
        js = sorted(glob.glob(os.path.join(si.out, "race_result_*.json")))
        laps, best, hits = None, None, None
        if js:
            j = json.load(open(js[-1]))
            laps = j.get("laps_completed")
            hits = j.get("collisions", {}).get("total")
            lt = [x["time"] for x in j.get("laps", []) if not x.get("total") and not x.get("partial")]
            best = min(lt) if lt else None
        try:
            sr = float(open(os.path.join(si.out, "scan_rate.txt")).read().split()[0])
        except (OSError, ValueError, IndexError):
            sr = float("nan")
        tl = si.timeline
        rows.append(dict(
            n=n, pin=int(a.pin), omp_passive=int(a.omp_passive), inst=i, startup_s=round(tl.get("mppi_ready", float("nan")) - tl.get("t0", 0), 1),
            base_s=round(tl.get("base_ready", 0) - tl.get("t0", 0), 1), pf_s=round(tl.get("pf_ready", 0) - tl.get("base_ready", 0), 1),
            race_s=round(tl.get("race_ready", 0) - tl.get("pf_ready", 0), 1), mppi_s=round(tl.get("mppi_ready", 0) - tl.get("race_ready", 0), 1),
            all_up_s=round(t_up, 1), scan_hz=round(sr, 1), rt_factor=round(sr / 100.0, 3),
            calc_mean=round(statistics.mean(calc), 2) if calc else "", calc_p95=round(sorted(calc)[int(0.95 * (len(calc) - 1))], 2) if calc else "",
            calc_p99=round(sorted(calc)[int(0.99 * (len(calc) - 1))], 2) if calc else "", calc_max=round(max(calc), 1) if calc else "",
            overrun_pct=round(100.0 * sum(c > 25.0 for c in calc) / max(1, len(calc)), 2),
            pf_jumps=m.get("pf_jumps"), laps=laps, best=best, hits=hits,
            inst_cpu_cores=round((c1[i] - c0[i]) / HZ / w, 2),
            sys_busy_pct=round(100.0 * (b1 - b0) / max(1, tot1 - tot0), 1)))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, nargs="+", default=[1, 2, 4])
    ap.add_argument("--drive", type=float, default=120)
    ap.add_argument("--obs", type=int, default=3)
    ap.add_argument("--params", default=os.path.join(EXP, "configs/learn1/s4_best_t38.yaml"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--pin", action="store_true")
    ap.add_argument("--omp-passive", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "bench.csv")
    for n in a.n:
        print(f"=== N={n} pin={a.pin}", flush=True)
        rows = run_n(n, a, a.out)
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            if new:
                w.writeheader()
            w.writerows(rows)
        for r in rows:
            print(r, flush=True)
        time.sleep(5)


if __name__ == "__main__":
    main()
