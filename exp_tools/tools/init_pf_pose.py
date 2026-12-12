#!/usr/bin/env python3
"""Initialize PF from experiment GT or an explicit Berlin map pose."""
# [담당] 함수마다 아래 주석. 지도 좌표로 처음 위치 지정(--source map, 데모용)은 이해담, GT 로 지정(실험용)과 /initialpose 발행은 지민혁이 시작
import argparse
import math
import sys
import time


# spin_until 함수는 지민혁 담당
def spin_until(rclpy, node, cond, timeout):
    t0 = time.monotonic()  # the system clock can jump (WSL2)
    while not cond() and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    return cond()


# parse_args 함수는 이해담 담당
def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("gt", "map"), default="gt")
    parser.add_argument("--x", type=float, help="Map x in meters")
    parser.add_argument("--y", type=float, help="Map y in meters")
    parser.add_argument("--yaw", type=float, help="Map yaw in radians")
    parser.add_argument("--validate-only", action="store_true", help="Validate options without starting ROS")
    args = parser.parse_args(argv)
    values = (args.x, args.y, args.yaw)
    if args.source == "map" and not all(value is not None and math.isfinite(value) for value in values):
        parser.error("--source map requires finite --x, --y and --yaw")
    if args.source == "gt" and any(value is not None for value in values):
        parser.error("--x, --y and --yaw require --source map")
    return args


# gt_pose 함수는 이해담 담당 (실험 도구 전용. 데모 run_demo.sh 는 --source map 만 씀)
def gt_pose(rclpy, node):
    from nav_msgs.msg import Odometry

    got = {}
    sub = node.create_subscription(Odometry, "/car_state/odom_GT", lambda m: got.setdefault("odom", m), 10)
    try:
        if spin_until(rclpy, node, lambda: "odom" in got, 30.0):
            return got["odom"].pose.pose
        print("init_pf_pose: /car_state/odom_GT 를 받지 못함", flush=True)
        return None
    finally:
        node.destroy_subscription(sub)


# initialize 함수는 이해담 담당 (지도 좌표, 확인·재시도), /initialpose 발행·PF 위치 구독·공분산 부분은 지민혁 담당
def initialize(rclpy, node, args):
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    got = {}
    node.create_subscription(PoseStamped, "/pf/viz/inferred_pose", lambda m: got.__setitem__("pf", m), 10)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    if args.source == "map":
        msg.pose.pose.position.x, msg.pose.pose.position.y = args.x, args.y
        msg.pose.pose.orientation.z = math.sin(args.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(args.yaw / 2)
        print(f"init_pf_pose: source=map x={args.x} y={args.y} yaw={args.yaw} rad", flush=True)
    else:
        pose = gt_pose(rclpy, node)
        if pose is None:
            return 1
        msg.pose.pose = pose

    if not spin_until(rclpy, node, lambda: pub.get_subscription_count() > 0, 15.0):
        print("init_pf_pose: /initialpose 구독자가 없음", flush=True)
        if args.source == "map":
            return 1
    p = msg.pose.pose.position
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
    msg.pose.covariance[35] = 0.005

    # pf_err 함수는 지민혁 담당
    def pf_err():
        q = got.get("pf")
        return math.hypot(q.pose.position.x - p.x, q.pose.position.y - p.y) if q else float("inf")

    # confirmed 함수는 이해담 담당
    def confirmed():
        if not pf_err() < 1.0:
            return False
        if args.source == "gt":
            return True
        pose = got["pf"]
        if pose.header.frame_id != "map":
            return False
        q = pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        delta = yaw - args.yaw
        return abs(math.atan2(math.sin(delta), math.cos(delta))) < math.pi / 6

    for attempt in range(1, 6):
        got.pop("pf", None)
        for _ in range(1 if args.source == "map" else 3):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            if args.source == "gt":
                rclpy.spin_once(node, timeout_sec=0.3)
        if args.source == "gt":
            got.pop("pf", None)
        if spin_until(rclpy, node, confirmed, 3.0):
            print(f"init_pf_pose: /initialpose -> ({p.x:.2f}, {p.y:.2f}), particle filter {pf_err():.2f} m "
                  f"(attempt {attempt})", flush=True)
            return 0
        print(f"init_pf_pose: attempt {attempt}: PF pose not confirmed (position error {pf_err():.1f} m)", flush=True)
    print(f"init_pf_pose: /initialpose -> ({p.x:.2f}, {p.y:.2f}) NOT confirmed", flush=True)
    return 1 if args.source == "map" else 0


# main 함수는 이해담 담당 (끝의 노드 정리 두 줄만 지민혁)
def main():
    argv = sys.argv[1:]
    split = argv.index("--ros-args") if "--ros-args" in argv else len(argv)
    args = parse_args(argv[:split])
    if args.validate_only:
        return 0

    import rclpy

    rclpy.init(args=[sys.argv[0], *argv[split:]])
    node = rclpy.create_node("init_pf_pose")
    try:
        return initialize(rclpy, node, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
