#!/usr/bin/env python3
"""GT-free /early_fusion/odom: our /drive speed command through the simulator's speed controller + IMU yaw rate.

Final evaluation forbids /car_state/odom_GT (the sim EKF's default odom input), so this node replaces the EKF
(run_exp.sh odom=model). Based on archive/mpcc/.../berlin_model_odom.py, plus reverse (the biased_mppi stall
recovery commands negative speed). Speed model = f110_gym dynamic_models pid + accl_constraints with
stack_master/config/SIM/sim_params.yaml:
  v > 0: accelerate kp = 10 a_max / v_max, brake kp = 10 a_max / -v_min
  v <= 0: brake kp = 2 a_max / v_max, reverse kp = 2 a_max / -v_min
  accel clipped to [-a_max, a_max * min(1, v_switch / v)], 0 at v_min / v_max.
Inputs: /drive (our command), IMU angular_velocity.z and linear_acceleration.x (param imu_topic). No ground truth.

Start gate: the simulator applies /drive only after it has discovered the controller's new publisher, which took
0~1.05 s after the first command (seed 42: car still for 1.05 s while the model reached 6 m/s -> PF jumped 3 m ahead and
never recovered). So the speed model is held at 0 until the IMU shows the car accelerating (|a_x| > arm_accel),
again after every /initialpose. The opposite also happens (seed 7: the car moved 0.6 s before this node received the
first /drive): while armed without a fresh command the speed follows the IMU acceleration (a_x * dt) instead.
The bridge's IMU a_x is a finite difference that spikes once on the first sim step (15~165 m/s^2, seen in 18 of 36
runs), so that fallback clips a_x to ACCEL_LIMIT * a_max (seed 8: a 112 m/s^2 spike left the speed 3.8 m/s high,
the PF jumped 2 m and the car never finished a lap).
"""
import math
import os

import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

ARM_ACCEL = 0.5        # [m/s^2] IMU longitudinal acceleration that proves the car has started
SUB_STEP = 0.002        # the gym integrates at 0.01 s
COMMAND_TIMEOUT = 0.5   # no command -> the stack stopped, brake to zero
ACCEL_LIMIT = 1.2       # x a_max: the IMU a_x is a finite difference and spikes (up to 165 m/s^2) on the first sim step


def load_sim_params():
    path = os.path.join(get_package_share_directory('stack_master'), 'config', 'SIM', 'sim_params.yaml')
    with open(path) as stream:
        return {k: float(v) for k, v in yaml.safe_load(stream).items()}


class ModelOdometry(Node):
    def __init__(self):
        super().__init__('model_odom')
        p = load_sim_params()
        self.a_max, self.v_switch, self.v_min, self.v_max = p['a_max'], p['v_switch'], p['v_min'], p['v_max']
        imu_topic = self.declare_parameter('imu_topic', '/vesc/sensors/imu/raw').value
        dbg = self.declare_parameter('debug_csv', '').value
        self.dbg = open(dbg, 'w') if dbg else None
        if self.dbg: self.dbg.write('stamp,ax,rate,target,fresh,model_v,imu_v\n')
        self.imu_v = 0.0
        self.x = self.y = self.yaw = self.speed = self.target = 0.0
        self.previous_stamp = None
        self.command_stamp = None
        self.armed = False
        self.publisher = self.create_publisher(Odometry, '/early_fusion/odom', 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_command, 10)
        self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_reset, 10)
        self.get_logger().info(f'model odom: imu {imu_topic}, a_max {self.a_max}, v_switch {self.v_switch}, '
                               f'v [{self.v_min}, {self.v_max}]')

    def on_reset(self, _):
        self.target = self.speed = 0.0
        self.command_stamp = None
        self.armed = False

    def on_command(self, msg):
        if math.isfinite(msg.drive.speed):
            self.target = min(max(msg.drive.speed, self.v_min), self.v_max)
            self.command_stamp = self.get_clock().now()

    def acceleration(self, v, target):
        diff = target - v
        if v > 0.0:
            kp = 10.0 * self.a_max / self.v_max if diff > 0 else 10.0 * self.a_max / -self.v_min
        else:
            kp = 2.0 * self.a_max / self.v_max if diff > 0 else 2.0 * self.a_max / -self.v_min
        a = kp * diff
        upper = self.a_max * self.v_switch / v if v > self.v_switch else self.a_max
        if (v <= self.v_min and a <= 0) or (v >= self.v_max and a >= 0):
            return 0.0
        return min(max(a, -self.a_max), upper)

    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        previous, self.previous_stamp = self.previous_stamp, stamp
        rate = msg.angular_velocity.z
        if previous is None or not math.isfinite(rate) or not 0.0 < stamp - previous < 0.2:
            return
        dt = stamp - previous
        fresh = (self.command_stamp is not None and
                 (self.get_clock().now() - self.command_stamp).nanoseconds * 1e-9 <= COMMAND_TIMEOUT)
        target = self.target if fresh else 0.0
        if not self.armed:  # (also covers a stale command before the start)
            accel = msg.linear_acceleration.x
            if math.isfinite(accel) and abs(accel) > ARM_ACCEL:
                self.armed = True
                self.get_logger().info(f'car started (IMU a_x {accel:.2f} m/s^2), speed model on')
            else:
                target = 0.0
        prior = self.speed
        ax = msg.linear_acceleration.x
        if self.armed and not fresh and math.isfinite(ax):
            # moving but our subscription has no (fresh) command yet: follow the IMU acceleration instead
            limit = ACCEL_LIMIT * self.a_max
            self.speed += min(max(ax, -limit), limit) * dt
        else:
            steps = max(1, int(math.ceil(dt / SUB_STEP)))
            h = dt / steps
            for _ in range(steps):
                self.speed += h * self.acceleration(self.speed, target)
        if math.isfinite(ax): self.imu_v += ax * dt
        if self.dbg: self.dbg.write(f'{stamp:.4f},{ax:.4f},{rate:.4f},{self.target:.3f},{int(fresh)},{self.speed:.4f},{self.imu_v:.4f}\n')
        heading = self.yaw + rate * dt / 2
        dist = (prior + self.speed) * dt / 2
        self.x += dist * math.cos(heading)
        self.y += dist * math.sin(heading)
        self.yaw = math.remainder(self.yaw + rate * dt, 2 * math.pi)
        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'car_state/base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = self.speed
        odom.twist.twist.angular.z = rate
        self.publisher.publish(odom)


def main():
    rclpy.init()
    node = ModelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
