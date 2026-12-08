#!/usr/bin/env python3
"""/scan 수신 주기 측정 (gym_bridge 는 10 ms tick 마다 /scan 을 낸다 -> 100 Hz 면 실시간).
사용: python3 scan_rate.py <seconds> <out.txt>   (ROS_DOMAIN_ID 로 인스턴스 선택)"""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    dur, out = float(sys.argv[1]), sys.argv[2]
    rclpy.init()
    node = rclpy.create_node("scan_rate_probe")
    n = [0]
    node.create_subscription(LaserScan, "/scan", lambda m: n.__setitem__(0, n[0] + 1), qos_profile_sensor_data)
    t_end = time.time() + 3.0
    while time.time() < t_end:  # warm-up (discovery)
        rclpy.spin_once(node, timeout_sec=0.1)
    n[0] = 0
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(node, timeout_sec=0.1)
    hz = n[0] / (time.time() - t0)
    open(out, "w").write(f"{hz:.2f} {n[0]}\n")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
