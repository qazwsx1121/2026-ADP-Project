"""Set the Berlin simulator and particle filter to the same starting pose.

With --sim-config the pose is the simulator's configured start (sx, sy, stheta in the
sim.yaml the bridge loads), so the car is not moved and only the particle filter is
initialised. This uses configuration, not ground truth."""

# [담당] 이 파일의 함수는 모두 서병수 담당 (12/10 MPCC 용으로 작성, 원본 archive/mpcc/berlin_mpcc/race_stack/stack_master/stack_master/berlin_start.py, 4792e24).
# 국소이가 12/13 최종 스택으로 그대로 옮김 (4e5aea6, 내용 변경 없음)

import argparse
import json
import math
import time
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args


def start_pose(waypoints_file):
    with open(waypoints_file) as stream:
        points = json.load(stream)['centerline_waypoints']['wpnts']
    # Leave room to cross the timing line after the car starts moving.
    distance = points[-1]['s_m'] - 0.8
    return min(points, key=lambda point: abs(point['s_m'] - distance))


def config_pose(sim_yaml):
    with open(sim_yaml) as stream:
        params = yaml.safe_load(stream)['bridge']['ros__parameters']
    return {'x_m': float(params['sx']), 'y_m': float(params['sy']), 'psi_rad': float(params['stheta'])}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('waypoints_file')
    parser.add_argument('--sim-config', default=None,
                        help='sim.yaml of the bridge: start where the simulator starts the car')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    point = config_pose(args.sim_config) if args.sim_config else start_pose(args.waypoints_file)
    rclpy.init()
    node = rclpy.create_node('berlin_start')
    try:
        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        deadline = time.monotonic() + 30.0
        while rclpy.ok() and time.monotonic() < deadline:
            subscribers = {
                endpoint.node_name
                for endpoint in node.get_subscriptions_info_by_topic('/initialpose')
            }
            if {'bridge', 'particle_filter'} <= subscribers and pub.get_subscription_count() >= 2:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        else:
            raise RuntimeError('Timed out waiting for the simulator and PF pose subscribers')

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = point['x_m']
        msg.pose.pose.position.y = point['y_m']
        yaw = point['psi_rad']
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        pub.publish(msg)
        if not pub.wait_for_all_acked(Duration(seconds=2)):
            raise RuntimeError('The start pose publish was not acknowledged')
        node.get_logger().info(
            f"Berlin start pose: x={point['x_m']:.3f}, y={point['y_m']:.3f}, "
            f'yaw={math.atan2(math.sin(yaw), math.cos(yaw)):.3f}'
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
