"""Short-term PF motion prior from drive commands and IMU yaw rate."""

import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class SensorOdometry(Node):
    def __init__(self):
        super().__init__('berlin_sensor_odom')
        self.x = self.y = self.yaw = self.speed = self.target = 0.0
        self.previous_stamp = None
        self.command_time = -math.inf
        self.publisher = self.create_publisher(Odometry, '/early_fusion/odom', 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_command, 10)
        self.create_subscription(Imu, '/vesc/sensors/imu/raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_reset, 10)

    def on_reset(self, _):
        # Preserve odom position continuity across a simulator reset.
        self.target = self.speed = 0.0
        self.command_time = -math.inf

    def on_command(self, msg):
        if math.isfinite(msg.drive.speed):
            self.target = max(msg.drive.speed, 0.0)
            self.command_time = time.monotonic()

    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        previous = self.previous_stamp
        self.previous_stamp = stamp
        rate = msg.angular_velocity.z
        if previous is None or not math.isfinite(rate) or not 0.0 < stamp - previous < .2:
            return
        dt = stamp - previous
        target = self.target if time.monotonic() - self.command_time <= .25 else 0.0
        prior_speed = self.speed
        self.speed += max(-3.0 * dt, min(2.0 * dt, target - self.speed))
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


def main():
    rclpy.init()
    node = SensorOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
