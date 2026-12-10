"""Berlin MPPI local planning and Pure Pursuit for the development simulator."""

import argparse
import ctypes
import math
from pathlib import Path
import signal
import time

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import Wpnt, WpntArray
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan

HORIZON = 30
DT = 0.05
GRID_SIZE = 500
CELL = 0.05
WHEELBASE = 0.3302
WAYPOINT_SPACING = 0.1
SCAN_OFFSET = 0.27
MAX_AGE = 0.35
FOOTPRINT_RADIUS = 0.19
DISK_OFFSETS = np.array([-.19, 0., .19])


def yaw_of(quaternion):
    return math.atan2(
        2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1 - 2 * (quaternion.y**2 + quaternion.z**2),
    )


class Solver:
    def __init__(self, path):
        self.library = ctypes.CDLL(str(path))
        self.library.berlin_mppi_grid_size.restype = ctypes.c_int
        if self.library.berlin_mppi_grid_size() != GRID_SIZE:
            raise RuntimeError('MPPI solver and planner grid sizes differ; rebuild the CUDA solver')
        array = np.ctypeslib.ndpointer(dtype=np.float32, flags='C_CONTIGUOUS')
        self.library.berlin_mppi_create.restype = ctypes.c_void_p
        self.library.berlin_mppi_destroy.argtypes = [ctypes.c_void_p]
        self.library.berlin_mppi_destroy.restype = None
        self.library.berlin_mppi_plan.argtypes = [
            ctypes.c_void_p, array, array, array, ctypes.c_float, ctypes.c_float, array,
        ]
        self.library.berlin_mppi_plan.restype = ctypes.c_int
        self.handle = self.library.berlin_mppi_create()
        if not self.handle:
            raise RuntimeError('Cannot initialize the CUDA MPPI solver')

    def plan(self, state, reference, clearance, origin):
        output = np.empty((HORIZON, 4), dtype=np.float32)
        result = self.library.berlin_mppi_plan(
            self.handle, state, reference, clearance, *origin, output,
        )
        if result < 0:
            raise RuntimeError('CUDA MPPI solve failed')
        return output if result else None

    def close(self):
        self.library.berlin_mppi_destroy(self.handle)


class Planner(Node):
    def __init__(self, solver, speed):
        super().__init__('berlin_mppi')
        self.solver = solver
        self.speed = speed
        self.state = self.scan = self.map = self.track = None
        self.pose_time = self.scan_time = -math.inf
        self.clearance = None
        self.origin = None
        self.avoidance_offset = 0.0
        self.status = "waiting for sensor data"

        self.publisher = self.create_publisher(WpntArray, '/local_waypoints', 1)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(WpntArray, '/global_waypoints', self.on_track, 1)
        self.create_subscription(Odometry, '/pf/pose/odom', self.on_pose, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.update)

    def on_map(self, msg):
        self.map = msg.info, np.asarray(msg.data).reshape(msg.info.height, msg.info.width)

    def on_track(self, msg):
        if len(msg.wpnts) < 3:
            return
        points = np.array([(w.x_m, w.y_m, w.psi_rad, w.kappa_radpm) for w in msg.wpnts], dtype=np.float64)
        if np.linalg.norm(points[-1, :2] - points[0, :2]) < 1e-3:
            points = points[:-1]
        closed = np.vstack((points, points[0]))
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(closed[:, :2], axis=0), axis=1))]
        self.track = closed, arc

    def on_pose(self, msg):
        pose = msg.pose.pose
        self.state = np.array(
            [pose.position.x, pose.position.y, yaw_of(pose.orientation),
             max(msg.twist.twist.linear.x, 0.)], dtype=np.float32,
        )
        self.pose_time = time.monotonic()

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def make_grid(self):
        x, y, yaw, _ = self.state
        origin = np.array([x, y]) - GRID_SIZE * CELL / 2
        centers = (np.arange(GRID_SIZE) + .5) * CELL
        xx, yy = np.meshgrid(origin[0] + centers, origin[1] + centers)
        info, map_data = self.map
        col = np.floor((xx - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((yy - info.origin.position.y) / info.resolution).astype(int)
        inside = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
        occupied = np.ones((GRID_SIZE, GRID_SIZE), dtype=bool)
        occupied[inside] = map_data[row[inside], col[inside]] != 0

        ranges = np.asarray(self.scan.ranges)
        valid = np.isfinite(ranges) & (ranges >= self.scan.range_min) & (ranges < self.scan.range_max)
        angles = yaw + self.scan.angle_min + self.scan.angle_increment * np.flatnonzero(valid)
        hit_x = x + SCAN_OFFSET * math.cos(yaw) + ranges[valid] * np.cos(angles)
        hit_y = y + SCAN_OFFSET * math.sin(yaw) + ranges[valid] * np.sin(angles)
        col = np.floor((hit_x - origin[0]) / CELL).astype(int)
        row = np.floor((hit_y - origin[1]) / CELL).astype(int)
        inside = (col >= 0) & (col < GRID_SIZE) & (row >= 0) & (row < GRID_SIZE)
        occupied[row[inside], col[inside]] = True
        return distance_transform_edt(~occupied).astype(np.float32) * CELL, origin

    def footprint_clearance(self, x, y, heading):
        x = np.asarray(x)[..., None] + np.cos(heading)[..., None] * DISK_OFFSETS
        y = np.asarray(y)[..., None] + np.sin(heading)[..., None] * DISK_OFFSETS
        col = np.floor((x - self.origin[0]) / CELL).astype(int)
        row = np.floor((y - self.origin[1]) / CELL).astype(int)
        valid = (col >= 0) & (col < GRID_SIZE) & (row >= 0) & (row < GRID_SIZE)
        values = np.zeros_like(x)
        values[valid] = self.clearance[row[valid], col[valid]]
        return values.min(axis=-1)

    def reference_offset(self, points, arc, position, lateral, speed):
        # Test lateral offsets together within one planner before selecting the MPPI reference.
        distance = np.linspace(.15, min(2.45, 1.4 + .7 * speed), 24)
        ahead = (position + distance) % arc[-1]
        center_x = np.interp(ahead, arc, points[:, 0])
        center_y = np.interp(ahead, arc, points[:, 1])
        heading = np.interp(ahead, arc, np.unwrap(points[:, 2]))
        options = np.array([0., -.35, .35, -.65, .65, -.95, .95,
                            np.clip(self.avoidance_offset, -.95, .95)])
        blend = 1.0 - np.exp(-distance / .55)
        offset = lateral + (options[:, None] - lateral) * blend
        clear = self.footprint_clearance(center_x - offset * np.sin(heading),
                                          center_y + offset * np.cos(heading), heading)
        # A shift costs less than committing to a passage with little room.
        risk = np.maximum(.42 - clear, 0.)
        blocked = np.maximum(.22 - clear, 0.)
        score = (15. * np.mean(risk**2, axis=1) + 55. * np.max(blocked**2, axis=1)
                 + .10 * options**2 + .08 * (options - self.avoidance_offset)**2)
        choice = int(np.argmin(score))
        self.avoidance_offset = float(options[choice])
        return distance, clear[choice]

    def reference(self):
        points, arc = self.track
        x, y, yaw, speed = self.state
        nearest = np.argmin(np.sum((points[:-1, :2] - (x, y))**2, axis=1))
        position = arc[nearest]
        start_x, start_y, start_yaw, _ = points[nearest]
        lateral = -(x - start_x) * math.sin(start_yaw) + (y - start_y) * math.cos(start_yaw)
        clearance_distance, clearance = self.reference_offset(points, arc, position, lateral, speed)
        clearance_speed = np.minimum(self.speed, .9 + 8. * np.maximum(clearance - FOOTPRINT_RADIUS, 0.))
        target = np.empty(HORIZON)
        speeds = np.empty(HORIZON)
        start_position = position
        # Bound each target by the speed that can brake for upcoming curvature.
        braking = 1.8
        response_time = .22
        preview_distance = max(1.2, speed * response_time + speed**2 / (2. * braking))
        preview = np.linspace(0., preview_distance, 24)
        for i in range(HORIZON):
            stations = (position + preview) % arc[-1]
            curvature = np.abs(np.interp(stations, arc, points[:, 3]))
            corner_speed_sq = 1.5 / np.maximum(curvature, 1e-3)
            braking_room = np.maximum(preview - speed * response_time, 0.)
            clearance_room = np.maximum(clearance_distance - (position - start_position)
                                        - speed * response_time, 0.)
            # Only constrain speed from clearance stations still ahead of this rollout step.
            clearance_bound_sq = np.where(
                clearance_distance >= position - start_position,
                clearance_speed**2 + 2. * braking * clearance_room, np.inf,
            )
            cruise = min(self.speed, math.sqrt(np.min(corner_speed_sq + 2. * braking * braking_room)),
                         math.sqrt(np.min(clearance_bound_sq)))
            speed += float(np.clip(cruise - speed, -braking * DT, 1.5 * DT))
            position += speed * DT
            target[i] = position % arc[-1]
            speeds[i] = speed
        heading = yaw + np.arctan2(np.sin(points[:, 2] - yaw), np.cos(points[:, 2] - yaw))
        ref_yaw = np.interp(target, arc, heading)
        offset = self.avoidance_offset + (lateral - self.avoidance_offset) * np.exp(
            -np.cumsum(speeds) * DT / .55
        )
        return np.column_stack((
            np.interp(target, arc, points[:, 0]) - offset * np.sin(ref_yaw),
            np.interp(target, arc, points[:, 1]) + offset * np.cos(ref_yaw),
            ref_yaw,
            speeds,
        )).astype(np.float32)

    def update(self):
        msg = WpntArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        fresh = time.monotonic() - min(self.pose_time, self.scan_time) < MAX_AGE
        self.status = "sensor data missing or stale"
        if fresh and self.track is not None and self.map is not None and np.isfinite(self.state).all():
            self.clearance, self.origin = self.make_grid()
            path = self.solver.plan(self.state, self.reference(), self.clearance, self.origin)
            self.status = "MPPI rejected the predicted path"
            if path is not None:
                self.status = "MPPI predicted path too short"
                path = np.vstack((self.state, path))
                arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
                stations = np.r_[np.arange(0., arc[-1], WAYPOINT_SPACING), arc[-1]]
                # Keep a short, collision-checked MPPI prefix so the tracker can
                # creep and replan when a tight obstacle passage has little room.
                if arc[-1] < .06:
                    stations = np.empty(0)
                if len(stations) >= 2:
                    self.status = "path available"
                    for i, values in enumerate(zip(*(np.interp(stations, arc, path[:, k]) for k in (0, 1, 3)))):
                        x, y, speed = values
                        wp = Wpnt(id=i, x_m=x, y_m=y, vx_mps=min(speed, self.speed))
                        msg.wpnts.append(wp)
        self.publisher.publish(msg)


class PurePursuit(Node):
    def __init__(self, planner):
        super().__init__('berlin_mppi_pp')
        self.planner = planner
        self.path = None
        self.path_time = -math.inf
        self.stop_reason = None
        self.stop_since = time.monotonic()
        self.stop_logged = False
        self.publisher = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.create_subscription(WpntArray, '/local_waypoints', self.on_path, 1)
        self.create_timer(0.025, self.update)

    def on_path(self, msg):
        self.path = msg.wpnts
        self.path_time = time.monotonic()

    def stop(self, reason=None):
        self.publisher.publish(AckermannDriveStamped())
        now = time.monotonic()
        if reason != self.stop_reason:
            self.stop_reason = reason
            self.stop_since = now
            self.stop_logged = False
        if reason and not self.stop_logged and now - self.stop_since >= .5:
            planner = self.planner
            detail = ""
            if planner.state is not None and planner.clearance is not None:
                x, y, yaw, speed = planner.state
                clearance = planner.footprint_clearance(x, y, yaw)
                detail = (f" x={x:.2f} y={y:.2f} speed={speed:.2f}"
                          f" clearance={clearance:.2f} offset={planner.avoidance_offset:+.2f}")
            self.get_logger().warn(f"Stopped: {reason}{detail}")
            self.stop_logged = True

    def update(self):
        planner = self.planner
        if not self.path or time.monotonic() - min(self.path_time, planner.pose_time, planner.scan_time) > MAX_AGE:
            self.stop(planner.status if not self.path else "stale path or sensors")
            return
        x, y, yaw, speed = planner.state
        lookahead = 0.32 + 0.25 * speed
        goal = next((p for p in self.path if math.hypot(p.x_m - x, p.y_m - y) >= lookahead), None)
        short_goal = goal is None
        if short_goal:
            goal = self.path[-1]
            lookahead = math.hypot(goal.x_m - x, goal.y_m - y)
            if speed > .2 or lookahead < .06:
                self.stop("no waypoint at PP lookahead")
                return
        dx, dy = goal.x_m - x, goal.y_m - y
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        if forward <= 0:
            self.stop("PP goal behind vehicle")
            return
        lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
        curvature = np.clip(2 * lateral / (dx * dx + dy * dy),
                            -math.tan(.4189) / WHEELBASE, math.tan(.4189) / WHEELBASE)
        # Inspect the arc the tracker can actually execute over its lookahead.
        distances = np.arange(0., lookahead + CELL, CELL)
        angles = yaw + curvature * distances
        if abs(curvature) < 1e-5:
            arc_x = x + distances * math.cos(yaw)
            arc_y = y + distances * math.sin(yaw)
        else:
            arc_x = x + (np.sin(angles) - math.sin(yaw)) / curvature
            arc_y = y + (math.cos(yaw) - np.cos(angles)) / curvature
        if np.any(planner.footprint_clearance(arc_x, arc_y, angles) < FOOTPRINT_RADIUS):
            self.stop("PP execution arc blocked")
            return

        self.stop_reason = None
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = math.atan(WHEELBASE * curvature)
        cmd.drive.speed = min(goal.vx_mps, .45) if short_goal else goal.vx_mps
        self.publisher.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--solver', type=Path, default=Path('build/berlin_mppi/libberlin_mppi_solver.so'))
    parser.add_argument('--speed', type=float, default=.8)
    parser.add_argument('--drive', action='store_true', help='Publish simulated drive commands')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0. < args.speed <= 8.0:
        parser.error('--speed must be greater than 0 and at most 8.0 m/s for the development test')
    solver = Solver(args.solver.resolve())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    planner = Planner(solver, args.speed)
    tracker = PurePursuit(planner) if args.drive else None
    executor = SingleThreadedExecutor()
    executor.add_node(planner)
    if tracker is not None:
        executor.add_node(tracker)
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.1)
    finally:
        if tracker is not None:
            if rclpy.ok():
                tracker.stop()
                tracker.publisher.wait_for_all_acked(Duration(seconds=.5))
            tracker.destroy_node()
        planner.destroy_node()
        solver.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
