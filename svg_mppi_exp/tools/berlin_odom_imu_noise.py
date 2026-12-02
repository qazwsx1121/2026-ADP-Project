#!/usr/bin/env python3
"""Copy a prepared Berlin SQLite replay bag with optional EKF input noise."""

import argparse
import math
from pathlib import Path
import random
import tempfile


ODOM = "/car_state/odom_GT"
IMU = "/vesc/sensors/imu/raw"
SENSOR_TYPES = {ODOM: "nav_msgs/msg/Odometry", IMU: "sensor_msgs/msg/Imu"}


def nonnegative_float(value):
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise argparse.ArgumentTypeError("expected a finite, nonnegative number")
    return number


class InputNoise:
    def __init__(self, odom_sigma, yaw_sigma, yaw_rate_sigma, seed):
        self.odom_sigma = odom_sigma
        self.yaw_sigma = yaw_sigma
        self.yaw_rate_sigma = yaw_rate_sigma
        rng = random.Random(seed)
        self.odom_rng = random.Random(rng.getrandbits(64))
        self.yaw_rng = random.Random(rng.getrandbits(64))
        self.yaw_rate_rng = random.Random(rng.getrandbits(64))

    def enabled_for(self, topic):
        if topic == ODOM:
            return self.odom_sigma > 0
        return topic == IMU and (self.yaw_sigma > 0 or self.yaw_rate_sigma > 0)

    def apply(self, topic, msg):
        if topic == ODOM and self.odom_sigma > 0:
            velocity = msg.twist.twist.linear
            velocity.x += self.odom_rng.gauss(0, self.odom_sigma)
            velocity.y += self.odom_rng.gauss(0, self.odom_sigma)
        if topic == IMU and self.yaw_sigma > 0 and msg.orientation_covariance[0] != -1.0:
            q = msg.orientation
            # Rotate about the world vertical axis while preserving roll and pitch.
            half_yaw = self.yaw_rng.gauss(0, self.yaw_sigma) / 2.0
            sin_yaw, cos_yaw = math.sin(half_yaw), math.cos(half_yaw)
            x, y, z, w = q.x, q.y, q.z, q.w
            q.x, q.y = cos_yaw * x - sin_yaw * y, cos_yaw * y + sin_yaw * x
            q.z, q.w = cos_yaw * z + sin_yaw * w, cos_yaw * w - sin_yaw * z
        if topic == IMU and self.yaw_rate_sigma > 0 and msg.angular_velocity_covariance[0] != -1.0:
            msg.angular_velocity.z += self.yaw_rate_rng.gauss(0, self.yaw_rate_sigma)


def copy_bag(source, destination, noise):
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.utilities import get_message

    converter = rosbag2_py.ConverterOptions("cdr", "cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id="sqlite3"), converter)
    topics = {topic.name: topic for topic in reader.get_all_topics_and_types()}
    for name, kind in SENSOR_TYPES.items():
        topic = topics.get(name)
        if topic is None or topic.type != kind or topic.serialization_format != "cdr":
            raise ValueError(f"expected {kind} (cdr) on {name}")

    message_types = {
        name: get_message(kind) for name, kind in SENSOR_TYPES.items() if noise.enabled_for(name)
    }
    counts = dict.fromkeys(SENSOR_TYPES, 0)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(destination), storage_id="sqlite3"), converter)
    for topic in topics.values():
        writer.create_topic(topic)
    while reader.has_next():
        name, data, stamp_ns = reader.read_next()
        if name in counts:
            counts[name] += 1
        if name in message_types:
            msg = deserialize_message(data, message_types[name])
            noise.apply(name, msg)
            data = serialize_message(msg)
        writer.write(name, data, stamp_ns)
    del writer
    if not all(counts.values()):
        raise ValueError("the bag must contain both odometry and IMU messages")
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="existing prepared replay bag directory (SQLite3)")
    parser.add_argument("destination", type=Path, help="new bag directory")
    parser.add_argument("--odom-sigma", type=nonnegative_float, default=0.0, help="vx/vy noise SD (m/s)")
    parser.add_argument("--imu-yaw-sigma", type=nonnegative_float, default=0.0, help="yaw noise SD (rad)")
    parser.add_argument("--imu-yaw-rate-sigma", type=nonnegative_float, default=0.0, help="yaw-rate noise SD (rad/s)")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    source, destination = args.source.resolve(), args.destination.resolve()
    if not (source / "metadata.yaml").is_file():
        parser.error(f"bag metadata not found in {source}")
    if destination.exists() or source in destination.parents:
        parser.error("destination must be new and outside the source bag")
    noise = InputNoise(args.odom_sigma, args.imu_yaw_sigma, args.imu_yaw_rate_sigma, args.seed)
    try:
        with tempfile.TemporaryDirectory(dir=destination.parent) as directory:
            output = Path(directory) / destination.name
            counts = copy_bag(source, output, noise)
            output.rename(destination)
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")
    print(f"{destination}: odom={counts[ODOM]} imu={counts[IMU]} seed={args.seed}")


if __name__ == "__main__":
    main()
