#!/usr/bin/env python3
"""[1208_v2] 충돌 직전 MPPI 상태 그림: bag(/mppi/local_costmap, best_path, guide_path, reference_path, /car_state/odom, /drive,
/sim/collision)에서 충돌 시각 앞 구간을 프레임으로 그린다. 진단 전용 (평가 경로와 무관).

  python3 apex_frames.py <bag_dir> <out_dir> [--before 1.6 1.2 0.9 0.6 0.3 0.0] [--map <waypoints.json>]
"""
import argparse
import bisect
import json
import math
import os

import numpy as np


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out = {t: [] for t in topics}
    while r.has_next():
        name, data, t = r.read_next()
        if name in out:
            out[name].append((t * 1e-9, deserialize_message(data, get_message(types[name]))))
    return out


def at(seq, t):
    ts = [x[0] for x in seq]
    i = bisect.bisect_right(ts, t) - 1
    return seq[i][1] if i >= 0 else None


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--before", nargs="+", type=float, default=[1.6, 1.2, 0.9, 0.6, 0.3, 0.0])
    ap.add_argument("--map", default=os.path.expanduser("~/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json"))
    a = ap.parse_args()
    tops = ["/mppi/local_costmap", "/mppi/best_path", "/mppi/guide_path", "/mppi/reference_path", "/car_state/odom", "/drive",
            "/sim/collision", "/mppi/collision_rate"]
    B = read_bag(a.bag, tops)
    w = json.load(open(a.map))["global_traj_wpnts_iqp"]["wpnts"]
    rl = np.array([[p["x_m"], p["y_m"], p["psi_rad"], p["d_left"], p["d_right"]] for p in w])
    left = np.c_[rl[:, 0] - np.sin(rl[:, 2]) * rl[:, 3], rl[:, 1] + np.cos(rl[:, 2]) * rl[:, 3]]
    right = np.c_[rl[:, 0] + np.sin(rl[:, 2]) * rl[:, 4], rl[:, 1] - np.cos(rl[:, 2]) * rl[:, 4]]
    ev, prev = [], "none"
    for t, m in B["/sim/collision"]:  # onset of each collision (the topic repeats while the car is stuck)
        if m.data and m.data != "none" and prev in ("", "none"):
            ev.append(t)
        prev = m.data
    os.makedirs(a.out, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for k, tc in enumerate(ev):
        fig, axs = plt.subplots(2, 3, figsize=(13, 8.6))
        od = at(B["/car_state/odom"], tc)
        cx, cy = od.pose.pose.position.x, od.pose.pose.position.y
        for ax, db in zip(axs.flat, a.before):
            t = tc - db
            cm = at(B["/mppi/local_costmap"], t)
            if cm is not None:  # grid is in base_link: place occupied cells with the pose at the costmap stamp
                g = np.array(cm.data, dtype=float).reshape(cm.info.height, cm.info.width)
                ox, oy, res = cm.info.origin.position.x, cm.info.origin.position.y, cm.info.resolution
                r_, c_ = np.nonzero(g > 50)
                px, py = ox + (c_ + 0.5) * res, oy + (r_ + 0.5) * res
                ts = cm.header.stamp.sec + cm.header.stamp.nanosec * 1e-9
                po = at(B["/car_state/odom"], t)
                if po is not None:
                    yw = yaw_of(po.pose.pose.orientation)
                    X = po.pose.pose.position.x + px * math.cos(yw) - py * math.sin(yw)
                    Y = po.pose.pose.position.y + px * math.sin(yw) + py * math.cos(yw)
                    ax.scatter(X, Y, s=2, c="#9a9a9a", marker="s", linewidths=0)
            ax.plot(left[:, 0], left[:, 1], color="#6b6b6b", lw=0.8)
            ax.plot(right[:, 0], right[:, 1], color="#6b6b6b", lw=0.8)
            ax.plot(rl[:, 0], rl[:, 1], color="#cccccc", lw=0.8, ls="--")
            for top, col, lab in (("/mppi/reference_path", "#00b894", "reference (guide-shifted)"), ("/mppi/best_path", "#f47230", "MPPI best"),):
                p = at(B[top], t)
                if p is not None and p.poses:
                    xy = np.array([[q.pose.position.x, q.pose.position.y] for q in p.poses])
                    ax.plot(xy[:, 0], xy[:, 1], color=col, lw=1.8, label=lab)
            o = at(B["/car_state/odom"], t)
            if o is not None:
                x, y, yw = o.pose.pose.position.x, o.pose.pose.position.y, yaw_of(o.pose.pose.orientation)
                c, s = math.cos(yw), math.sin(yw)
                box = np.array([[0.29, 0.10], [0.29, -0.10], [-0.29, -0.10], [-0.29, 0.10], [0.29, 0.10]])
                ax.plot(x + box[:, 0] * c - box[:, 1] * s, y + box[:, 0] * s + box[:, 1] * c, color="#257de0", lw=1.5)
            dr = at(B["/drive"], t)
            cr = at(B["/mppi/collision_rate"], t)
            ax.set_title(f"t-{db:.1f} s  steer {dr.drive.steering_angle:+.2f}  v {dr.drive.speed:.2f}  coll {cr.data if cr else float('nan'):.2f}"
                         if dr else f"t-{db:.1f} s", fontsize=9, loc="left")
            ax.set_xlim(cx - 2.5, cx + 2.5)
            ax.set_ylim(cy - 2.5, cy + 2.5)
            ax.set_aspect("equal")
            ax.tick_params(labelsize=7)
        axs.flat[0].legend(fontsize=7, loc="upper left", frameon=False)
        fig.suptitle(f"collision {k} at bag t={tc - B['/car_state/odom'][0][0]:.1f} s (car box 0.58 x 0.20, grey = local costmap)", fontsize=10, x=0.01, ha="left")
        fig.tight_layout()
        f = os.path.join(a.out, f"collision_{k}.png")
        fig.savefig(f, dpi=110)
        plt.close(fig)
        print("wrote", f, "at", round(cx, 2), round(cy, 2))


if __name__ == "__main__":
    main()
