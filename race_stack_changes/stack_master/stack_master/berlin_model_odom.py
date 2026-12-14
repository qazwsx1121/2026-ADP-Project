"""PF motion prior from drive commands, the simulator's actuator model and IMU yaw rate.

Replaces the speed model of berlin_sensor_odom (fixed +2.0/-3.0 m/s^2 ramp)
with the speed controller the F1TENTH Gym applies to every /drive command
(f110_gym dynamic_models.pid and accl_constraints, parameters from
stack_master/config/SIM/sim_params.yaml):

    accel = kp * (v_cmd - v),  kp = 10 a_max / v_max (accelerate)
                               kp = 10 a_max / -v_min (brake)
    accel clipped to [-a_max, a_max * min(1, v_switch / v)]
    v <= 0 (reverse, 12/13 국소이: B59 stall recovery commands -0.4 m/s): kp = 2 a_max / v_max, 2 a_max / -v_min,
    accel 0 at v_min / v_max

No ground truth is used: inputs are our own /drive commands and the IMU
yaw rate and longitudinal acceleration. Output topic and message layout are unchanged (/early_fusion/odom).

Start handling (12/13 국소이, from exp_tools model_odom.py; 0-lap runs without it):
- The simulator applies /drive only after it has discovered our publisher (0~1.05 s after the first
  command). Integrating the command then (seed 42: car still for 1.05 s while the model reached 6 m/s)
  jumps the PF ahead for good. So the speed is held at 0 until the IMU shows the car accelerating
  (|a_x| > ARM_ACCEL), again after every /initialpose.
- The opposite also happens (seed 7: the car moved 0.6 s before this node got the first /drive):
  while started without a fresh command, the speed follows the IMU acceleration (a_x * dt).
- The bridge's IMU a_x is a finite difference that spikes once on the first sim step (15~165 m/s^2,
  18 of 36 runs), so that fallback clips a_x to ACCEL_LIMIT * a_max (seed 8: a 112 m/s^2 spike left
  the speed 3.8 m/s high and the car never finished a lap).
"""

# [담당] 서병수가 12/10 MPCC 용으로 작성 (원본: archive/mpcc/berlin_mpcc/race_stack/stack_master/stack_master/berlin_model_odom.py, 4792e24).
# 국소이가 12/13 최종 스택으로 옮기며 출발 순간 처리(4e5aea6)와 후진 표현(8701dc6)을 더함. 함수마다 아래 주석.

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

# Integration sub-step; the gym integrates at 0.01 s.
SUB_STEP = 0.002
# Without a fresh command the gym keeps applying the last one, but a silent
# driver means a stopped stack, so fall back to braking to zero after this.
COMMAND_TIMEOUT = 0.5
# ARM_ACCEL, ACCEL_LIMIT 은 국소이 담당 (출발 순간 처리)
# IMU longitudinal acceleration that proves the car has started [m/s^2]
ARM_ACCEL = 0.5
# IMU fallback clip, x a_max (the a_x finite difference spikes on the first sim step)
ACCEL_LIMIT = 1.2


# load_sim_params 함수는 서병수 담당
def load_sim_params():
    path = os.path.join(get_package_share_directory('stack_master'), 'config', 'SIM', 'sim_params.yaml')
    with open(path) as stream:
        return {key: float(value) for key, value in yaml.safe_load(stream).items()}


# ModelOdometry 클래스는 서병수 담당 (함수별로 국소이가 고친 부분은 각 함수 위 주석)
class ModelOdometry(Node):
    # __init__ 함수는 서병수 담당, 출발 감지 상태(armed)와 후진 속도 범위(v_min, v_max) 부분만 국소이 담당
    def __init__(self):
        super().__init__('berlin_model_odom')
        p = load_sim_params()
        self.a_max = p['a_max']
        self.v_switch = p['v_switch']
        self.v_min, self.v_max = p['v_min'], p['v_max']
        self.kp_accel = 10.0 * p['a_max'] / p['v_max']
        self.kp_brake = 10.0 * p['a_max'] / (-p['v_min'])
        self.x = self.y = self.yaw = self.speed = self.target = 0.0
        self.previous_stamp = None
        self.command_stamp = None
        self.armed = False
        self.publisher = self.create_publisher(Odometry, '/early_fusion/odom', 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_command, 10)
        self.create_subscription(Imu, '/vesc/sensors/imu/raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_reset, 10)
        self.get_logger().info(
            f'speed model: kp accel {self.kp_accel:.3f}, kp brake {self.kp_brake:.3f}, '
            f'a_max {self.a_max}, v_switch {self.v_switch}')

    # on_reset 함수는 서병수 담당, 출발 감지 초기화(armed) 한 줄만 국소이 담당
    def on_reset(self, _):
        # Keep odom position continuous across a simulator reset; only the speed restarts.
        self.target = self.speed = 0.0
        self.command_stamp = None
        self.armed = False

    # on_command 함수는 서병수 담당, 후진 명령을 v_min ~ v_max 로 받는 부분만 국소이 담당
    def on_command(self, msg):
        if math.isfinite(msg.drive.speed):
            self.target = min(max(msg.drive.speed, self.v_min), self.v_max)
            self.command_stamp = self.get_clock().now()

    # acceleration 함수는 서병수 담당, 정지·후진(v <= 0) 이득과 v_min / v_max 에서 멈추는 부분은 국소이 담당
    def acceleration(self, speed, target):
        diff = target - speed
        if speed > 0.0:
            accel = (self.kp_accel if diff > 0 else self.kp_brake) * diff
        else:  # standing or reversing: the gym's softer gains
            accel = 2.0 * self.a_max * diff / (self.v_max if diff > 0 else -self.v_min)
        if (speed <= self.v_min and accel <= 0) or (speed >= self.v_max and accel >= 0):
            return 0.0
        upper = self.a_max * self.v_switch / speed if speed > self.v_switch else self.a_max
        return min(max(accel, -self.a_max), upper)

    # on_imu 함수는 서병수 담당, 출발 감지(armed)·명령이 늦을 때 IMU 가속도 사용·튀는 값 자르기는 국소이 담당
    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        previous = self.previous_stamp
        self.previous_stamp = stamp
        rate = msg.angular_velocity.z
        if previous is None or not math.isfinite(rate) or not 0.0 < stamp - previous < .2:
            return
        dt = stamp - previous
        fresh = (self.command_stamp is not None and
                 (self.get_clock().now() - self.command_stamp).nanoseconds * 1e-9 <= COMMAND_TIMEOUT)
        target = self.target if fresh else 0.0
        ax = msg.linear_acceleration.x
        if not self.armed:
            if math.isfinite(ax) and abs(ax) > ARM_ACCEL:
                self.armed = True
                self.get_logger().info(f'car started (IMU a_x {ax:.2f} m/s^2), speed model on')
            else:
                target = 0.0
        prior_speed = self.speed
        if self.armed and not fresh and math.isfinite(ax):
            # moving but no (fresh) command here yet: follow the IMU acceleration instead
            limit = ACCEL_LIMIT * self.a_max
            self.speed += min(max(ax, -limit), limit) * dt
        else:
            steps = max(1, int(math.ceil(dt / SUB_STEP)))
            h = dt / steps
            for _ in range(steps):
                self.speed += h * self.acceleration(self.speed, target)
        heading = self.yaw + rate * dt / 2
        distance = (prior_speed + self.speed) * dt / 2
        self.x += distance * math.cos(heading)
        self.y += distance * math.sin(heading)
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


# main 함수는 서병수 담당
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
