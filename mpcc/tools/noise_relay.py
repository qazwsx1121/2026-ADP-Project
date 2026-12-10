"""Test tool: republish IMU and scan with Gaussian noise (and IMU bias) on separate topics.
Usage: noise_relay.py GYRO_STD ACC_STD GYRO_BIAS SCAN_STD"""
import sys, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
g_std, a_std, g_bias, r_std = map(float, sys.argv[1:5])
rclpy.init(); n = rclpy.create_node('noise_relay'); rng = np.random.default_rng()
pi = n.create_publisher(Imu, '/vesc/sensors/imu/noisy', qos_profile_sensor_data)
ps = n.create_publisher(LaserScan, '/scan_noisy', qos_profile_sensor_data)
def imu(m):
    m.angular_velocity.z += g_bias + rng.normal(0, g_std)
    m.linear_acceleration.x += rng.normal(0, a_std); m.linear_acceleration.y += rng.normal(0, a_std)
    pi.publish(m)
def scan(m):
    r = np.asarray(m.ranges, dtype=np.float32); r = r + rng.normal(0, r_std, r.shape).astype(np.float32)
    m.ranges = r.tolist(); ps.publish(m)
n.create_subscription(Imu, '/vesc/sensors/imu/raw', imu, qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
try: rclpy.spin(n)
except KeyboardInterrupt: pass
