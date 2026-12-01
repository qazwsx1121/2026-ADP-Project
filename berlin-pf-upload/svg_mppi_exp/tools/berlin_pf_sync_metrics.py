#!/usr/bin/env python3
"""Score the six Berlin PF replays on a common physical-time window."""
import argparse
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path
import sqlite3
import struct

NS = 1_000_000_000


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def ground_truth(bag, epoch):
    """Read CDR nav_msgs/Odometry from the Humble sqlite3 replay bag."""
    truth = {}
    for file in sorted(bag.glob("*.db3")):
        with sqlite3.connect(f"{file.resolve().as_uri()}?mode=ro", uri=True) as db:
            blobs = db.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id "
                               "WHERE t.name='/car_state/odom_GT' ORDER BY m.id")
            for (blob,) in blobs:
                if blob[:2] != b"\x00\x01":
                    raise ValueError("Expected little-endian CDR")
                sec, ns = struct.unpack_from("<iI", blob, 4)
                offset = 12
                for _ in range(2):
                    offset = 4 + ((offset - 4 + 3) // 4) * 4
                    (n,) = struct.unpack_from("<I", blob, offset)
                    offset += 4 + n
                offset = 4 + ((offset - 4 + 7) // 8) * 8
                x, y, _, qx, qy, qz, qw = struct.unpack_from("<7d", blob, offset)
                yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
                truth[sec*NS + ns - epoch] = (x, y, yaw)
    if not truth:
        raise ValueError("Replay bag is missing ground truth odometry")
    return truth


def sample(times, poses, t):
    i = bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return poses[t]
    if i == 0 or i == len(times):
        raise ValueError(f"Cannot interpolate outside recorded support at {t/NS:.3f} s")
    a, b = times[i-1], times[i]
    p, q = poses[a], poses[b]
    f = (t-a)/(b-a)
    return p[0]+f*(q[0]-p[0]), p[1]+f*(q[1]-p[1]), p[2]+f*wrap(q[2]-p[2])


def percentile(values, p):
    return sorted(values)[math.ceil(p*len(values))-1]


def scores(folder, epoch, truth, grid):
    gt_times = sorted(truth)
    with (folder/"updates.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))
    poses = {int(row["stamp_ns"])-epoch: tuple(float(row[k]) for k in ("x", "y", "yaw"))
             for row in rows}
    times = sorted(poses)
    errors = [math.dist(sample(times, poses, t)[:2], sample(gt_times, truth, t)[:2]) for t in grid]
    window = [t for t in times if grid[0] <= t <= grid[-1]]
    gaps, jumps = [], []
    raw_jumps = 0
    for a, b in zip(window, window[1:]):
        change = wrap(poses[b][2]-poses[a][2])
        gt_change = wrap(sample(gt_times, truth, b)[2]-sample(gt_times, truth, a)[2])
        residual = math.degrees(wrap(change-gt_change))
        raw_jumps += abs(math.degrees(change)) >= 20
        gaps.append(b-a)
        if abs(residual) >= 20:
            jumps.append((folder.name, a/NS, b/NS, math.degrees(change),
                          math.degrees(gt_change), residual))
    scans = [int(row["scan_ns"]) for row in rows]
    result = {
        "run": folder.name, "pf_outputs": len(window), "yaw_jumps_20": len(jumps),
        "raw_yaw_jumps_20": raw_jumps,
        "rmse_m": math.sqrt(sum(x*x for x in errors)/len(errors)),
        "p95_m": percentile(errors, .95), "max_m": max(errors),
        "gap_p95_ms": percentile(gaps, .95)/1e6, "gap_max_ms": max(gaps)/1e6,
        "gaps_ge_100ms": sum(x >= 100_000_000 for x in gaps),
        "duplicate_scan_stamps": len(scans)-len(set(scans)),
        "future_scan_vs_ekf_trigger": sum(int(r["scan_ns"]) > int(r["trigger_ekf_ns"]) for r in rows),
        "output_not_at_scan": sum(r["scan_ns"] != r["stamp_ns"] for r in rows),
    }
    return result, jumps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, help="Folder containing B and manifest.json")
    parser.add_argument("runs", type=Path, help="Folder created by berlin_pf_sync_ab.py")
    args = parser.parse_args()
    epoch = json.loads((args.inputs/"manifest.json").read_text())["B"]["start_ns"]
    truth = ground_truth(args.inputs/"B", epoch)
    grid = list(range(100_000_000, 19_300_000_001, 10_000_000))
    stats, all_jumps = [], []
    for i in range(1, 4):
        for mode in ("baseline", "synced"):
            result, jumps = scores(args.runs/f"{mode}_{i}", epoch, truth, grid)
            stats.append(result)
            all_jumps.extend(jumps)
    with (args.runs/"metrics.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=stats[0].keys())
        writer.writeheader()
        writer.writerows(stats)
    with (args.runs/"yaw_jumps.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("run", "start_gym_s", "end_gym_s", "pf_delta_deg",
                         "gt_delta_deg", "residual_deg"))
        writer.writerows(all_jumps)
    for row in stats:
        print(json.dumps(row))


if __name__ == "__main__":
    main()
