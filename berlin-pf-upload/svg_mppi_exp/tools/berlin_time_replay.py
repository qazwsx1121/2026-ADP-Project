#!/usr/bin/env python3
"""Prepare matched Berlin localization replays and compare recorded outputs."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sqlite3
import statistics

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


NS = 10**9
GT = "/car_state/odom_GT"
EKF = "/early_fusion/odom"
PF = "/pf/pose/odom"
INPUTS = {GT, "/scan", "/vesc/sensors/imu/raw", "/tf", "/tf_static"}
BRIDGE_TF = {
    ("map", "car_state/base_link"),
    ("car_state/base_link", "car_state/laser"),
    ("car_state/front_left_hinge", "car_state/front_left_wheel"),
    ("car_state/front_right_hinge", "car_state/front_right_wheel"),
}


def messages(bag, topics):
    for file in sorted(Path(bag).glob("*.db3")):
        with sqlite3.connect(f"{file.resolve().as_uri()}?mode=ro", uri=True) as db:
            for name, kind, stamp, data in db.execute(
                "SELECT t.name,t.type,m.timestamp,m.data FROM messages m "
                "JOIN topics t ON t.id=m.topic_id ORDER BY m.id"
            ):
                if name in topics:
                    yield name, kind, stamp, deserialize_message(data, get_message(kind))


def header_ns(header):
    return header.stamp.sec * NS + header.stamp.nanosec


def stamp_header(header, stamp):
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, NS)


def interpolate(times, values, stamp):
    i = bisect.bisect_right(times, stamp)
    if i == 0:
        return values[0]
    if i == len(times):
        return values[-1]
    a, b = times[i - 1], times[i]
    return values[i - 1] + (values[i] - values[i - 1]) * (stamp - a) // (b - a)


def prepare(args):
    offered_qos = {}
    for file in sorted(args.bag.glob("*.db3")):
        with sqlite3.connect(f"{file.resolve().as_uri()}?mode=ro", uri=True) as db:
            offered_qos.update(db.execute("SELECT name,offered_qos_profiles FROM topics"))
    with open(args.steps, newline="") as file:
        steps = {int(r["stamp_ns"]): (int(r["step"]), float(r["vx"]))
                 for r in csv.DictReader(file)}
    first_drive = next((header_ns(m.header) for _, _, _, m in
                        messages(args.bag, {"/drive"}) if abs(m.drive.speed) > 0.05), None)
    if first_drive is None:
        raise SystemExit("No nonzero /drive command in source bag")
    start = next(t for t, (_, speed) in sorted(steps.items())
                 if t >= first_drive and abs(speed) > 0.05)
    start_step = steps[start][0]
    earliest = start - NS
    latest = max(r for _, _, r, _ in messages(args.bag, INPUTS))
    # Stationary preroll uses one shared one-second timeline so both filters start.
    def physical(stamp):
        return start + (steps[stamp][0] - start_step) * 10_000_000 if stamp >= start else stamp

    samples = sorted(t for t in steps if earliest <= t <= latest)
    mapped = [physical(t) for t in samples]
    if any(a > b for a, b in zip(mapped, mapped[1:])):
        raise SystemExit("Nonmonotonic physical steps in selected CSV interval")

    args.output.mkdir(parents=True, exist_ok=True)
    if any((args.output / name).exists() for name in ("A", "B", "manifest.json")):
        raise SystemExit("Choose a new output directory")
    manifest = {}
    for mode in ("A", "B"):
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(args.output / mode), storage_id="sqlite3"),
                    rosbag2_py.ConverterOptions("cdr", "cdr"))
        registered = set()
        last_time = earliest - 100_000_000
        counts = {}

        def write(topic, kind, stamp, msg):
            nonlocal last_time
            if topic not in registered:
                writer.create_topic(rosbag2_py.TopicMetadata(
                    name=topic, type=kind, serialization_format="cdr",
                    offered_qos_profiles=offered_qos.get(topic, "")))
                registered.add(topic)
            last_time = max(stamp, last_time + 1)
            writer.write(topic, serialize_message(msg), last_time)
            counts[topic] = counts.get(topic, 0) + 1

        init = PoseWithCovarianceStamped()
        init.header.frame_id = "map"
        stamp_header(init.header, last_time)
        init.pose.pose.position.x, init.pose.pose.position.y = args.x, args.y
        init.pose.pose.orientation.z = math.sin(args.yaw / 2)
        init.pose.pose.orientation.w = math.cos(args.yaw / 2)
        init.pose.covariance[0] = init.pose.covariance[7] = 0.01
        init.pose.covariance[35] = 0.005
        write("/initialpose", "geometry_msgs/msg/PoseWithCovarianceStamped", last_time, init)

        for name, kind, received, msg in messages(args.bag, INPUTS):
            if name in ("/tf", "/tf_static"):
                if name == "/tf_static":
                    msg.transforms = [tf for tf in msg.transforms
                                      if tf.child_frame_id.startswith("car_state/")]
                    if msg.transforms:
                        write(name, kind, earliest, msg)
                    continue
                msg.transforms = [
                    tf for tf in msg.transforms
                    if (tf.header.frame_id, tf.child_frame_id) in BRIDGE_TF
                    and earliest <= header_ns(tf.header) <= latest
                    and header_ns(tf.header) in steps
                ]
                if not msg.transforms:
                    continue
                if mode == "B":
                    for tf in msg.transforms:
                        stamp_header(tf.header, physical(header_ns(tf.header)))
            else:
                stamp = header_ns(msg.header)
                if not earliest <= stamp <= latest or stamp not in steps:
                    continue
                if mode == "B":
                    stamp_header(msg.header, physical(stamp))
            when = received if mode == "A" else interpolate(samples, mapped, received)
            write(name, kind, max(earliest, when), msg)
        del write
        del writer
        stop = next(t for t in samples if steps[t][0] >= start_step + 200)
        manifest[mode] = {"start_ns": start, "end_ns": stop if mode == "A" else physical(stop),
                          "counts": counts}
    if manifest["A"]["counts"] != manifest["B"]["counts"]:
        raise SystemExit("A and B input topic counts differ")
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest, indent=2))


def position(pose):
    return pose.position.x, pose.position.y


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compare(args):
    manifest = json.loads((args.inputs / "manifest.json").read_text())
    for mode, result in (("A", args.result_a), ("B", args.result_b)):
        start, end = (manifest[mode][key] for key in ("start_ns", "end_ns"))
        gt = {}
        for _, _, _, msg in messages(args.inputs / mode, {GT}):
            gt[header_ns(msg.header)] = (position(msg.pose.pose), yaw(msg.pose.pose.orientation))
        gt_times = sorted(gt)

        def truth(stamp):
            i = bisect.bisect_left(gt_times, stamp)
            if i < len(gt_times) and gt_times[i] == stamp:
                return gt[stamp]
            if i == 0 or i == len(gt_times):
                return None
            a, b = gt_times[i - 1:i + 1]
            pa, ya = gt[a]
            pb, yb = gt[b]
            f = (stamp - a) / (b - a)
            return ((pa[0] + f * (pb[0] - pa[0]), pa[1] + f * (pb[1] - pa[1])),
                    ya + f * wrap(yb - ya))

        ekf, pf, pf_tf = {}, [], {}
        for name, _, received, msg in messages(result, {EKF, PF, "/tf"}):
            if name == EKF:
                ekf[header_ns(msg.header)] = position(msg.pose.pose)
            elif name == PF:
                pose = msg.pose.pose
                pf.append((received, (*position(pose), yaw(pose.orientation))))
            else:
                for tf in msg.transforms:
                    if (tf.header.frame_id, tf.child_frame_id) == ("map", "laser"):
                        p, q = tf.transform.translation, tf.transform.rotation
                        key = tuple(round(x, 8) for x in (p.x, p.y, yaw(q)))
                        pf_tf.setdefault(key, []).append((received, header_ns(tf.header)))

        ekf_times = sorted(t for t in ekf if start <= t <= end and truth(t))
        if len(ekf_times) < 2:
            raise SystemExit(f"{mode}: missing EKF samples in the first two physical seconds")
        errors, gt_distance, ekf_distance = [], 0.0, 0.0
        for a, b in zip(ekf_times, ekf_times[1:]):
            expected = math.dist(truth(a)[0], truth(b)[0])
            observed = math.dist(ekf[a], ekf[b])
            gt_distance += expected
            ekf_distance += observed
            errors.append(abs(observed - expected))
        if not pf_tf or not pf:
            raise SystemExit(f"{mode}: record both /pf/pose/odom and /tf")
        pf_yaw = {}
        matched_pf = 0
        for received, xyz in pf:
            matches = pf_tf.get(tuple(round(x, 8) for x in xyz))
            if not matches:
                continue
            _, stamp = min(matches, key=lambda pair: abs(pair[0] - received))
            matched_pf += 1
            if truth(stamp):
                pf_yaw[stamp] = xyz[2]
        yaw_end = end if args.yaw_window == "first2" else gt_times[-1]
        angles = sorted(t for t in pf_yaw if start <= t <= yaw_end)
        if len(angles) < 2:
            raise SystemExit(f"{mode}: insufficient PF poses matched to PF TF")
        jumps = [
            abs(math.degrees(wrap(wrap(pf_yaw[b] - pf_yaw[a]) -
                                  wrap(truth(b)[1] - truth(a)[1]))))
            for a, b in zip(angles, angles[1:])
        ]
        print(f"{mode}: EKF pairs={len(errors)}, GT={gt_distance:.3f} m, "
              f"EKF={ekf_distance:.3f} m, signed error={ekf_distance-gt_distance:+.3f} m, "
              f"mean absolute interval error={statistics.mean(errors):.3f} m")
        print(f"{mode}: PF/TF matched={matched_pf}/{len(pf)}, yaw pairs={len(jumps)}, "
              f"jumps >=20 deg={sum(j >= 20 for j in jumps)}, max={max(jumps):.2f} deg")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    make = commands.add_parser("prepare")
    for name in ("bag", "steps", "output"):
        make.add_argument(name, type=Path)
    for name in ("x", "y", "yaw"):
        make.add_argument("--" + name, type=float, required=True,
                          help="Berlin map pose; yaw in radians")
    score = commands.add_parser("compare")
    for name in ("inputs", "result_a", "result_b"):
        score.add_argument(name, type=Path)
    score.add_argument("--yaw-window", choices=("first2", "all"), default="first2")
    args = parser.parse_args()
    if args.command == "prepare":
        prepare(args)
    else:
        compare(args)


if __name__ == "__main__":
    main()
