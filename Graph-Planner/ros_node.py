#!/usr/bin/env python3
"""ROS 2 adapter for the Berlin graph planner running in the course simulator."""

import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

from graph_planner import DistanceMap, GraphPlanner, Parameters, Reference


def yaw(quaternion):
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class GraphController(Node):
    def __init__(self):
        super().__init__("berlin_graph")
        self.cfg = Parameters(speed_cap=float(self.declare_parameter("speed_cap", Parameters().speed_cap).value))
        self.laser_offset = float(self.declare_parameter("laser_x", 0.275).value)
        self.reference = self.map = self.planner = self.odom = self.scan = None
        self.map_frame = "map"
        self.started = False
        self.next_path_publish = 0.0
        self.drive = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        self.path = self.create_publisher(Path, "/mppi/best_path", 1)
        self.calc = self.create_publisher(Float32, "/mppi/calculation_time", 1)
        self.create_subscription(Odometry, "/car_state/odom", self.receive_odom, qos_profile_sensor_data)
        scan_topic = self.declare_parameter("scan_topic", "/scan").value
        self.create_subscription(LaserScan, scan_topic, self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(WpntArray, "/global_waypoints_scaled", self.receive_reference, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.receive_map, latched)
        self.create_timer(0.025, self.control)

    def receive_reference(self, message):
        if self.reference is not None or len(message.wpnts) < 20:
            return
        self.reference = Reference(np.array([(point.x_m, point.y_m) for point in message.wpnts]))

    def receive_map(self, message):
        if self.map is not None:
            return
        info = message.info
        if abs(yaw(info.origin.orientation)) > 1e-6:
            self.get_logger().error("Expected Berlin map with an axis-aligned origin")
            return
        free = np.asarray(message.data).reshape(info.height, info.width) == 0
        self.map = DistanceMap(free, info.resolution, [info.origin.position.x, info.origin.position.y])
        self.map_frame = message.header.frame_id or "map"

    def receive_odom(self, message):
        pose = message.pose.pose
        sample = (np.array([pose.position.x, pose.position.y]), yaw(pose.orientation),
                  max(0.0, message.twist.twist.linear.x), time.monotonic())
        if np.all(np.isfinite(sample[0])) and math.isfinite(sample[1]) and math.isfinite(sample[2]):
            self.odom = sample

    def receive_scan(self, message):
        if self.odom is None:
            return
        ranges = np.asarray(message.ranges, dtype=float)
        valid = np.isfinite(ranges) & (ranges > message.range_min) & (ranges < min(8.0, message.range_max))
        indices = np.flatnonzero(valid)
        if len(indices) < 5:
            return
        xy, heading, _, _ = self.odom
        angles = message.angle_min + indices * message.angle_increment + heading
        laser = xy + self.laser_offset * np.array([math.cos(heading), math.sin(heading)])
        points = laser + ranges[valid, None] * np.column_stack((np.cos(angles), np.sin(angles)))
        self.scan = (points, time.monotonic())

    def control(self):
        if self.planner is None:
            if self.reference is None or self.map is None or self.odom is None or self.scan is None:
                return
            self.planner = GraphPlanner(self.reference, self.map, self.cfg)
        xy, heading, speed, odom_received = self.odom
        points, scan_received = self.scan
        before = time.monotonic()
        stale = before - min(odom_received, scan_received) > 0.20
        command = AckermannDriveStamped()
        if not stale:
            command.drive.steering_angle, command.drive.speed = self.planner.plan(xy, heading, speed, points)
        elif not self.started:
            return
        command.header.stamp = self.get_clock().now().to_msg()
        self.drive.publish(command)
        self.calc.publish(Float32(data=(time.monotonic() - before) * 1000))

        if not self.started:
            self.started = True
            self.get_logger().info("Berlin graph controller ready")
        if before >= self.next_path_publish and self.path.get_subscription_count() and not stale:
            self.next_path_publish = before + 0.1
            path = Path()
            path.header.stamp = command.header.stamp
            path.header.frame_id = self.map_frame
            for x, y in self.planner.path:
                point = PoseStamped()
                point.header = path.header
                point.pose.position.x = float(x)
                point.pose.position.y = float(y)
                point.pose.orientation.w = 1.0
                path.poses.append(point)
            self.path.publish(path)


def main():
    rclpy.init()
    node = GraphController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
