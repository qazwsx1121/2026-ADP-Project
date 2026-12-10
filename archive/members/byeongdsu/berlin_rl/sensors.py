"""Actor observations shared by training and standalone ROS deployment."""
from collections import deque
import json
import math
from pathlib import Path
import time

from ackermann_msgs.msg import AckermannDriveStamped
from gymnasium import spaces
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "stack_master/maps/berlin"


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Raceline:
    def __init__(self, key="global_traj_wpnts_iqp"):
        waypoints = json.loads((MAP / "global_waypoints.json").read_text())[key]["wpnts"]
        self.points = np.array([(w["x_m"], w["y_m"], w["kappa_radpm"]) for w in waypoints])
        if np.linalg.norm(self.points[-1, :2] - self.points[0, :2]) > .001:
            self.points = np.vstack([self.points, self.points[0]])
        self.vectors = np.diff(self.points[:, :2], axis=0)
        self.lengths = np.linalg.norm(self.vectors, axis=1)
        self.stations = np.r_[0., np.cumsum(self.lengths)]
        self.length = self.stations[-1]

    def project(self, x, y):
        delta = np.array([x, y]) - self.points[:-1, :2]
        t = np.clip(np.einsum("ij,ij->i", delta, self.vectors) / np.maximum(self.lengths**2, 1e-8), 0., 1.)
        error = delta - t[:, None] * self.vectors
        index = np.argmin(np.einsum("ij,ij->i", error, error))
        return self.stations[index] + t[index] * self.lengths[index]

    def project_near(self, x, y, previous, travel):
        """Search a physically reachable arc window, including across the lap seam."""
        window = 1.8 * travel + .05
        starts = (self.stations[:-1] - previous + self.length / 2) % self.length - self.length / 2
        active = (starts <= window) & (starts + self.lengths >= -window) & (self.lengths > 1e-8)
        origins = self.points[:-1, :2][active]
        vectors = self.vectors[active]
        lengths = self.lengths[active]
        starts = starts[active]
        delta = np.array([x, y]) - origins
        u = np.einsum("ij,ij->i", delta, vectors) / lengths
        u = np.clip(u, np.maximum(0., -window - starts), np.minimum(lengths, window - starts))
        error = delta - u[:, None] / lengths[:, None] * vectors
        index = np.argmin(np.einsum("ij,ij->i", error, error))
        return (previous + starts[index] + u[index]) % self.length

    def relative(self, pose, offsets):
        x, y, angle = pose
        s = (self.project(x, y) + offsets) % self.length
        dx = np.interp(s, self.stations, self.points[:, 0]) - x
        dy = np.interp(s, self.stations, self.points[:, 1]) - y
        c, sin = math.cos(angle), math.sin(angle)
        curvature = np.interp(s, self.stations, self.points[:, 2])
        return np.column_stack(((c * dx + sin * dy) / 8, (-sin * dx + c * dy) / 4, curvature)).ravel()

    def delta(self, old, new):
        return (new - old + self.length / 2) % self.length - self.length / 2


class Sensors(Node):
    def __init__(self, cfg, publish_drive=True):
        super().__init__("berlin_sac_actor")
        self.cfg = cfg
        self.track = Raceline()
        self.offsets = np.asarray(cfg["lookahead_stations"])
        self.messages = {}
        self.command = (0., 0.)
        self.history = deque(maxlen=cfg["history"])
        self.space = spaces.Dict({
            "scan": spaces.Box(0., 1., (cfg["history"], cfg["scan_beams"]), np.float32),
            "state": spaces.Box(-5., 5., (cfg["history"], 4 + 3 * len(self.offsets)), np.float32),
        })
        self.drive = self.create_publisher(AckermannDriveStamped, "/drive", 10) if publish_drive else None
        for name, msg, topic in (("scan", LaserScan, "/scan"), ("pf", Odometry, "/pf/pose/odom"),
                                  ("speed", Odometry, "/early_fusion/odom"),
                                  ("imu", Imu, "/vesc/sensors/imu/raw")):
            self.create_subscription(msg, topic,
                                     lambda value, key=name: self.receive(key, value), qos_profile_sensor_data)

    def receive(self, name, message):
        stamp = stamp_ns(message)
        if stamp >= self.messages.get(name, (0, 0, None))[0]:
            self.messages[name] = stamp, time.monotonic(), message

    def ready(self, after=0):
        if not all(key in self.messages for key in ("scan", "pf", "speed", "imu")):
            return False
        values = [self.messages[key] for key in ("scan", "pf", "speed", "imu")]
        stamps = [value[0] for value in values]
        return (min(stamps) > after and max(stamps) - min(stamps) <= 300_000_000
                and time.monotonic() - min(value[1] for value in values) < .45)

    def send(self, steering, speed):
        if self.count_publishers("/drive") != 1:
            raise RuntimeError("Expected exactly one /drive publisher")
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive.publish(msg)
        self.command = (steering, speed)
        return stamp_ns(msg)

    def action(self, action, limit):
        if not np.isfinite(action).all():
            raise ValueError("Nonfinite actor action")
        steer = np.clip(action[0], -1, 1) * self.cfg["max_steering"]
        speed = (np.clip(action[1], -1, 1) + 1) * .5 * limit
        return self.send(steer, speed)

    def observation(self, rng=None, noise=0.):
        scan = np.asarray(self.messages["scan"][2].ranges)
        if scan.size < self.cfg["scan_beams"] or not np.isfinite(scan).any():
            raise RuntimeError("Invalid LiDAR frame")
        scan = np.clip(np.nan_to_num(scan, nan=0., posinf=30., neginf=0.), 0, 12)
        chunks = np.array_split(scan, self.cfg["scan_beams"])
        scan = np.asarray([part.min() for part in chunks], dtype=np.float32)
        pf = self.messages["pf"][2].pose.pose
        x, y, angle = pf.position.x, pf.position.y, yaw(pf.orientation)
        speed = self.messages["speed"][2].twist.twist.linear.x
        rate = self.messages["imu"][2].angular_velocity.z
        if noise and rng is not None:
            scan += rng.normal(0., .06 * noise, len(scan))
            x, y, angle, speed, rate = np.asarray([x, y, angle, speed, rate]) + (
                rng.normal(size=5) * noise * [.035, .035, .02, .12, .04]
            )
        state = np.r_[speed / 10, rate / 5, self.command[0] / self.cfg["max_steering"],
                      self.command[1] / 10, self.track.relative((x, y, angle), self.offsets)]
        if not np.isfinite(state).all():
            raise RuntimeError("Invalid actor state")
        frame = (np.clip(scan / 12, 0., 1.), np.clip(state, -5., 5.).astype(np.float32))
        if not self.history:
            self.history.extend([frame] * self.cfg["history"])
        else:
            self.history.append(frame)
        scans, states = zip(*self.history)
        return {"scan": np.stack(scans), "state": np.stack(states)}
