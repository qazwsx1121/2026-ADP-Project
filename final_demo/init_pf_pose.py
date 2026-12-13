#!/usr/bin/env python3
"""Initialize the particle filter at an explicit Berlin map pose (no ground truth).

Demo copy of exp_tools/tools/init_pf_pose.py with the experiment-only GT mode removed:
it takes the pose only from --x/--y/--yaw. Used only for a manual restart;
the demo start itself is done by berlin_start (official start pose from sim.yaml).

    python3 init_pf_pose.py --x 6.082 --y -10.535 --yaw -1.7291
"""
# [담당] 함수마다 아래 주석. 지도 좌표로 처음 위치 지정은 이해담, /initialpose 발행·확인·재시도는 지민혁이 시작
# (실험용 원본 exp_tools/tools/init_pf_pose.py 에서 GT 모드(--source gt)를 뺀 데모용 사본, 국소이 12/14)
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
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--x", type=float, required=True, help="Map x in meters")
    parser.add_argument("--y", type=float, required=True, help="Map y in meters")
    parser.add_argument("--yaw", type=float, required=True, help="Map yaw in radians")
    parser.add_argument("--validate-only", action="store_true", help="Validate options without starting ROS")
    args = parser.parse_args(argv)
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error("--x, --y and --yaw must be finite")
    return args


# initialize 함수는 이해담 담당 (지도 좌표, 확인·재시도), /initialpose 발행·PF 위치 구독·공분산 부분은 지민혁 담당
def initialize(rclpy, node, args):
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    got = {}
    node.create_subscription(PoseStamped, "/pf/viz/inferred_pose", lambda m: got.__setitem__("pf", m), 10)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x, msg.pose.pose.position.y = args.x, args.y
    msg.pose.pose.orientation.z = math.sin(args.yaw / 2)
    msg.pose.pose.orientation.w = math.cos(args.yaw / 2)
    print(f"init_pf_pose: map pose x={args.x} y={args.y} yaw={args.yaw} rad", flush=True)

    if not spin_until(rclpy, node, lambda: pub.get_subscription_count() > 0, 15.0):
        print("init_pf_pose: /initialpose 구독자가 없음", flush=True)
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
        pose = got["pf"]
        if pose.header.frame_id != "map":
            return False
        q = pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        delta = yaw - args.yaw
        return abs(math.atan2(math.sin(delta), math.cos(delta))) < math.pi / 6

    for attempt in range(1, 6):
        got.pop("pf", None)
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        if spin_until(rclpy, node, confirmed, 3.0):
            print(f"init_pf_pose: /initialpose -> ({p.x:.2f}, {p.y:.2f}), particle filter {pf_err():.2f} m "
                  f"(attempt {attempt})", flush=True)
            return 0
        print(f"init_pf_pose: attempt {attempt}: PF pose not confirmed (position error {pf_err():.1f} m)", flush=True)
    print(f"init_pf_pose: /initialpose -> ({p.x:.2f}, {p.y:.2f}) NOT confirmed", flush=True)
    return 1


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
