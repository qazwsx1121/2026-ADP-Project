#!/usr/bin/env python3
"""IMU/odom 노이즈 (실험용): 최종 평가에서 IMU·odom 에 노이즈를 넣는다는 공지에 대비.

  /car_state/odom_GT       -> /car_state/odom_noisy        (속도에 노이즈·스케일 오차)
  /vesc/sensors/imu/raw    -> /vesc/sensors/imu/raw_noisy  (각속도 노이즈·바이어스, 방향 노이즈·드리프트)

run_exp.sh 가 수업 스택의 EKF 를 끄고, 입력 토픽만 위의 노이즈 토픽으로 바꾼 같은 EKF(robot_localization, ekf_sim.yaml)를
다시 띄운다. 시뮬레이터와 수업 스택 파일은 바꾸지 않는다. EKF 가 쓰는 값은 odom 의 vx, vy 와 IMU 의 yaw, yaw rate 뿐이다.

파라미터 (모두 0 = 노이즈 없음):
  vsig   [m/s]   odom 속도(vx, vy) 가우시안 노이즈 표준편차
  vscale [-]     odom 속도 스케일 오차 (0.03 = 3% 빠르게 읽힘, 바퀴 지름 오차 흉내)
  gsig   [rad/s] IMU 각속도(z) 가우시안 노이즈 표준편차
  gbias  [rad/s] IMU 각속도(z) 바이어스
  ysig   [rad]   IMU 방향(yaw) 가우시안 노이즈 표준편차
  ydrift [rad/s] IMU 방향(yaw) 드리프트 (시간에 따라 누적)
  seed   int
"""
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


class OdomImuNoise(Node):
    def __init__(self):
        super().__init__("odom_imu_noise")
        d = ParameterDescriptor(dynamic_typing=True)
        p = {k: float(self.declare_parameter(k, 0.0, d).value) for k in ("vsig", "vscale", "gsig", "gbias", "ysig", "ydrift")}
        self.__dict__.update(p)
        self.rng = np.random.default_rng(int(self.declare_parameter("seed", 0, d).value))
        self.t0 = time.monotonic()  # drift clock: the system clock can jump (WSL2)
        self.pub_odom = self.create_publisher(Odometry, "/car_state/odom_noisy", 10)
        self.pub_imu = self.create_publisher(Imu, "/vesc/sensors/imu/raw_noisy", 10)
        self.create_subscription(Odometry, "/car_state/odom_GT", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/vesc/sensors/imu/raw", self.on_imu, qos_profile_sensor_data)
        self.get_logger().info("odom/imu noise: " + " ".join(f"{k}={v}" for k, v in p.items()))

    def on_odom(self, m):
        t = m.twist.twist.linear
        k = 1.0 + self.vscale
        t.x = t.x * k + (self.rng.normal(0.0, self.vsig) if self.vsig > 0 else 0.0)
        t.y = t.y * k + (self.rng.normal(0.0, self.vsig) if self.vsig > 0 else 0.0)
        self.pub_odom.publish(m)

    def on_imu(self, m):
        if self.gsig > 0 or self.gbias != 0:
            m.angular_velocity.z += self.gbias + (self.rng.normal(0.0, self.gsig) if self.gsig > 0 else 0.0)
        dyaw = self.ydrift * (time.monotonic() - self.t0) + (self.rng.normal(0.0, self.ysig) if self.ysig > 0 else 0.0)
        if dyaw != 0.0:
            o = m.orientation
            x, y, z, w = qmul((0.0, 0.0, math.sin(0.5 * dyaw), math.cos(0.5 * dyaw)), (o.x, o.y, o.z, o.w))
            o.x, o.y, o.z, o.w = x, y, z, w
        self.pub_imu.publish(m)


def main():
    rclpy.init()
    rclpy.spin(OdomImuNoise())


if __name__ == "__main__":
    main()
