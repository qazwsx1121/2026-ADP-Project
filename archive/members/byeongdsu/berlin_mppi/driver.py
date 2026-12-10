"""Berlin MPPI local planning and Pure Pursuit for the development simulator."""

import argparse
import ctypes
import math
import os
from pathlib import Path
import signal
import time

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import Wpnt, WpntArray
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from numba import njit
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan

HORIZON = 30
DT = 0.05
GRID_SIZE = 500
CELL = 0.05
WHEELBASE = 0.3302
WAYPOINT_SPACING = 0.1
SCAN_OFFSET = 0.27
MAX_AGE = 0.35
# Longitudinal/lateral limits used for the reference speed profile and the PP
# stopping-distance checks. The simulator allows about 9.5 m/s^2 (a_max) and
# mu = 1.05; the original values (3.6 / 1.8 / 1.85) used a third of that.
# Environment overrides exist only for sweeps; the final run uses the defaults.
LAT_ACCEL = float(os.environ.get('BERLIN_LAT_ACCEL', 3.6))
BRAKE_DECEL = float(os.environ.get('BERLIN_BRAKE', 1.8))
DRIVE_ACCEL = float(os.environ.get('BERLIN_ACCEL', 1.85))
# Scan hits farther than this from any mapped wall are treated as obstacles.
# The clearance speed rule uses obstacles only: the raceline itself passes
# 0.44-0.8 m from walls, and walls are already handled by the MPPI cost.
OBSTACLE_WALL_GAP = 0.12
OBSTACLE_ONLY_SPEED = os.environ.get('BERLIN_OBSTACLE_ONLY_SPEED', '1') == '1'
FOOTPRINT_RADIUS = 0.19
DISK_OFFSETS = np.array([-.19, 0., .19])
# Same margin rule as solver.cu (required_clearance). A pose that is already
# inside FOOTPRINT_RADIUS must not reject every path at distance 0; require the
# current clearance instead and grow the requirement back with travelled distance.
ESCAPE_FLOOR = 0.14
ESCAPE_TOLERANCE = 0.01
ESCAPE_SLOPE = 0.10
# Matches creep_speed in solver.cu. PF speed noise is about +-0.1 m/s, so a
# 0.2 m/s threshold made a creeping car alternate between stop and go.
CREEP_SPEED = 0.45
# Successive MPPI solutions that stay within this lateral distance of the
# previous path are treated as sampling noise and blended; a larger change
# (new avoidance side, new obstacle) is taken immediately.
PATH_BLEND_DISTANCE = 0.12
PATH_BLEND_WEIGHT = 0.5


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
            ctypes.c_void_p, array, array, array, ctypes.c_float, ctypes.c_float, ctypes.c_void_p, array,
        ]
        self.library.berlin_mppi_plan.restype = ctypes.c_int
        self.handle = self.library.berlin_mppi_create()
        if not self.handle:
            raise RuntimeError('Cannot initialize the CUDA MPPI solver')

    def plan(self, state, reference, clearance, origin, nominal=None):
        output = np.empty((HORIZON, 4), dtype=np.float32)
        result = self.library.berlin_mppi_plan(
            self.handle, state, reference, clearance, *origin,
            None if nominal is None else nominal.ctypes.data, output,
        )
        if result < 0:
            raise RuntimeError('CUDA MPPI solve failed')
        if result == 2:
            output[:, 3] = np.minimum(output[:, 3], .30)
        return output if result else None

    def close(self):
        self.library.berlin_mppi_destroy(self.handle)


@njit
def bound(value, low, high):
    return min(max(value, low), high)


@njit
def required_clearance(start_clearance, distance):
    base = max(ESCAPE_FLOOR, min(FOOTPRINT_RADIUS, start_clearance - ESCAPE_TOLERANCE))
    return np.minimum(FOOTPRINT_RADIUS, base + ESCAPE_SLOPE * distance)


@njit
def grid_clearance(grid, origin, x, y, yaw):
    clearance = 10.
    for offset in (-.19, 0., .19):
        col = math.floor((x + offset * math.cos(yaw) - origin[0]) / CELL)
        row = math.floor((y + offset * math.sin(yaw) - origin[1]) / CELL)
        if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
            return 0.
        clearance = min(clearance, grid[row, col])
    return clearance


@njit
def tracker_rollout(grid, origin, waypoints, stations, end_station, x, y, yaw, speed,
                    steering, target_speed):
    elapsed_step = .025
    index = 0
    smallest = math.inf
    start_clearance = grid_clearance(grid, origin, x, y, yaw)
    travelled = 0.
    for _ in range(250):
        delta = waypoints[index:] - np.array([x, y])
        distances = np.hypot(delta[:, 0], delta[:, 1])
        nearest = int(np.argmin(distances))
        index += nearest
        if stations[index] >= end_station - .18:
            return True, smallest
        current = grid_clearance(grid, origin, x, y, yaw)
        if current < required_clearance(start_clearance, travelled):
            return False, smallest
        lookahead = (.25 + .21 * speed) * (.8 if current < .45 else 1.)
        goals = np.flatnonzero(distances[nearest:] >= lookahead)
        goal = nearest + int(goals[0]) if goals.size else len(delta) - 1
        dx, dy = delta[goal]
        actual = distances[goal]
        if actual < .06 or dx * math.cos(yaw) + dy * math.sin(yaw) <= 0:
            return False, smallest
        curvature = bound(2 * (-math.sin(yaw) * dx + math.cos(yaw) * dy) / actual**2,
                          -math.tan(.4189) / WHEELBASE, math.tan(.4189) / WHEELBASE)
        v = max(target_speed, speed)
        length = np.arange(0., max(lookahead, .22 * v + v**2 / 3.6) + CELL, CELL)
        angles = yaw + curvature * length
        if abs(curvature) < 1e-5:
            ax, ay = x + length * math.cos(yaw), y + length * math.sin(yaw)
        else:
            ax = x + (np.sin(angles) - math.sin(yaw)) / curvature
            ay = y + (math.cos(yaw) - np.cos(angles)) / curvature
        clearance = np.array([grid_clearance(grid, origin, ax[k], ay[k], angles[k])
                                  for k in range(len(angles))])
        smallest = min(smallest, current, float(clearance.min()))
        hazards = np.flatnonzero(clearance < required_clearance(start_clearance, travelled + length))
        command_speed = target_speed
        if hazards.size:
            hit = length[hazards[0]]
            if hit <= math.ceil(lookahead / CELL) * CELL + 1e-8:
                return False, smallest
            command_speed = min(command_speed, math.sqrt(.396**2 + 3.6 * (hit - CELL)) - .396)
        desired = math.atan(WHEELBASE * curvature)
        steering += float(bound(desired - steering, -3.2 * elapsed_step, 3.2 * elapsed_step))
        x += elapsed_step * speed * math.cos(yaw)
        y += elapsed_step * speed * math.sin(yaw)
        travelled += elapsed_step * speed
        yaw += elapsed_step * speed * math.tan(steering) / WHEELBASE
        speed += float(bound(command_speed - speed, -1.8 * elapsed_step, 1.5 * elapsed_step))
    return False, smallest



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
        self.active_corridor = None
        self.tracker_steering = 0.0
        self.checked_corridor_active = False
        self.corridor_alternates = []
        self.status = "waiting for sensor data"
        self.wall_distance = None
        self.obstacle_tree = None

        self.publisher = self.create_publisher(WpntArray, '/local_waypoints', 1)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(WpntArray, '/global_waypoints', self.on_track, 1)
        self.create_subscription(Odometry, '/pf/pose/odom', self.on_pose, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.update)

    def on_map(self, msg):
        self.map = msg.info, np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        # Static distance to mapped walls, used to separate obstacles from walls in the scan.
        self.wall_distance = distance_transform_edt(self.map[1] == 0) * msg.info.resolution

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
        received = time.monotonic()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        print("SENSOR", "pose", received, stamp, self.get_clock().now().nanoseconds,
              received - self.pose_time)
        self.pose_time = received

    def on_scan(self, msg):
        self.scan = msg
        if self.state is not None:
            angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
            ranges = np.asarray(msg.ranges)
            valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
            sectors = [(math.degrees(lo), math.degrees(hi),
                        float(np.min(ranges[valid & (angles >= lo) & (angles < hi)], initial=np.inf)))
                       for lo, hi in zip(np.linspace(-1.2, 1.2, 13)[:-1], np.linspace(-1.2, 1.2, 13)[1:])]
            print("SCAN_SECTORS", time.monotonic(), sectors)
            # Keep the beams as well: sectors alone cannot distinguish two obstacles.
        received = time.monotonic()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        print("SENSOR", "scan", received, stamp, self.get_clock().now().nanoseconds,
              received - self.scan_time)
        self.scan_time = received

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
        self.update_obstacles(hit_x, hit_y)
        return distance_transform_edt(~occupied).astype(np.float32) * CELL, origin

    def update_obstacles(self, hit_x, hit_y):
        info, _ = self.map
        col = np.floor((hit_x - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((hit_y - info.origin.position.y) / info.resolution).astype(int)
        inside = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
        away = np.zeros(len(hit_x), dtype=bool)
        away[inside] = self.wall_distance[row[inside], col[inside]] > OBSTACLE_WALL_GAP
        points = np.column_stack((hit_x[away], hit_y[away]))
        self.obstacle_tree = cKDTree(points) if len(points) else None

    def obstacle_clearance(self, x, y, heading):
        """Footprint clearance (same disks as footprint_clearance) to scan obstacles only."""
        if self.obstacle_tree is None:
            return np.full(np.shape(x), 10.)
        dx = np.asarray(x)[..., None] + np.cos(heading)[..., None] * DISK_OFFSETS
        dy = np.asarray(y)[..., None] + np.sin(heading)[..., None] * DISK_OFFSETS
        distance, _ = self.obstacle_tree.query(np.stack((dx, dy), axis=-1), distance_upper_bound=10.)
        return np.minimum(distance, 10.).min(axis=-1)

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
        # Explore intermediate offsets so a feasible narrow passage is not
        # missed between the original widely spaced reference candidates.
        options = np.r_[np.linspace(-.95, .95, 17),
                        np.clip(self.avoidance_offset, -.95, .95)]
        blend = 1.0 - np.exp(-distance / .55)
        offset = lateral + (options[:, None] - lateral) * blend
        clear = self.footprint_clearance(center_x - offset * np.sin(heading),
                                          center_y + offset * np.cos(heading), heading)
        # A shift costs less than committing to a passage with little room.
        risk = np.maximum(.42 - clear, 0.)
        blocked = np.maximum(.22 - clear, 0.)
        score = (22. * np.average(risk**2, axis=1, weights=np.exp(-distance / 1.5)) + 95. * np.max(blocked**2, axis=1)
                 + .10 * options**2 + .22 * (options - self.avoidance_offset)**2)
        # Score upcoming blockage separately from the clearance used for braking.
        far_distance = distance[-1] + np.linspace(.05, 1.5, 16)
        far_s = (position + far_distance) % arc[-1]
        far_heading = np.interp(far_s, arc, np.unwrap(points[:, 2]))
        far_offset = options[:, None] + (lateral - options[:, None]) * np.exp(-far_distance / .55)
        far_clear = self.footprint_clearance(
            np.interp(far_s, arc, points[:, 0]) - far_offset * np.sin(far_heading),
            np.interp(far_s, arc, points[:, 1]) + far_offset * np.cos(far_heading),
            far_heading,
        )
        far_penalty = 12. * np.max(np.maximum(.24 - far_clear, 0.)**2, axis=1)
        score += far_penalty
        choice = int(np.argmin(score))
        print("FAR_OPTIONS", time.monotonic(), choice,
              list(zip(options.tolist(), np.min(far_clear, axis=1).tolist(), far_penalty.tolist())))
        print("OPTIONS", time.monotonic(), choice,
              list(zip(options.tolist(), np.min(clear, axis=1).tolist(),
                       (.22 * (options - self.avoidance_offset)**2).tolist(), score.tolist())))
        self.avoidance_offset = float(options[choice])
        chosen = offset[choice]
        self.offset_obstacle_clear = self.obstacle_clearance(
            center_x - chosen * np.sin(heading), center_y + chosen * np.cos(heading), heading)
        return distance, clear[choice], far_clear[choice]

    def corridor_reference(self, points, arc, position, lateral, yaw):
        distance = np.linspace(0., 4.2, 43)
        stations = (position + distance) % arc[-1]
        center_x = np.interp(stations, arc, points[:, 0])
        center_y = np.interp(stations, arc, points[:, 1])
        heading = np.interp(stations, arc, np.unwrap(points[:, 2]))
        early, mid, peak, exit_offset = np.meshgrid(
            np.linspace(-.14, .14, 5), np.linspace(-.38, .38, 9),
            np.linspace(-.85, .85, 13), np.linspace(-.60, .60, 9),
            indexing='ij',
        )
        early, mid, passage, exit_offset = (v.ravel() for v in (early, mid, peak, exit_offset))
        error = math.atan2(math.sin(yaw - heading[0]), math.cos(yaw - heading[0]))
        start_slope = np.tan(np.clip(error, -.7, .7))
        d = CubicSpline(
            [0., 1.15, 1.85, 2.45, 3.15, 4.2],
            np.vstack((np.full_like(early, lateral), early, mid, passage, exit_offset,
                       np.zeros_like(early))),
            bc_type=((1, np.full_like(early, start_slope)), (1, np.zeros_like(early))),
        )(distance).T
        x = center_x - d * np.sin(heading)
        y = center_y + d * np.cos(heading)
        dx = np.gradient(x, axis=1)
        dy = np.gradient(y, axis=1)
        headings = np.unwrap(np.arctan2(dy, dx), axis=1)
        curvature = np.gradient(headings, axis=1) / np.maximum(np.hypot(dx, dy), .01)
        steer = np.arctan(WHEELBASE * curvature)
        clear = self.footprint_clearance(x, y, headings)
        start_clearance = float(self.footprint_clearance(*self.state[:3]))
        fits = np.all(clear >= required_clearance(start_clearance, distance), axis=1)
        usable = fits & (np.abs(steer[:, 2:-2]).max(axis=1) <= .4189)
        if not np.any(usable):
            print("CORRIDOR", time.monotonic(), "no feasible candidate", int(fits.sum()), float(np.min(np.abs(steer[:, 2:-2]).max(axis=1)[fits], initial=np.inf)), flush=True)
            return None
        scores = (55 * np.mean(np.maximum(.38 - clear, 0.)**2, axis=1)
                  + .10 * np.mean(d**2, axis=1) + .10 * np.mean(steer**2, axis=1)
                  + .025 * (passage - self.avoidance_offset)**2
                  + 35 * np.maximum(.32 - clear.min(axis=1), 0.)**2)
        def corridor_at(index):
            spatial_arc = np.r_[0., np.cumsum(np.hypot(np.diff(x[index]), np.diff(y[index])))]
            return spatial_arc, clear[index], x[index], y[index], headings[index], steer[index]

        i = np.argmin(np.where(usable, scores, np.inf))
        for side in (-1., 1.):
            eligible = np.flatnonzero(usable & (passage * side > .10))
            for alt in eligible[np.argsort(scores[eligible])[:2]]:
                if alt != i:
                    self.corridor_alternates.append((float(scores[alt]), float(passage[alt]), corridor_at(alt)))
        print("CORRIDOR", time.monotonic(), int(usable.sum()), passage[i], clear[i].min())
        self.avoidance_offset = float(passage[i])
        return corridor_at(i)

    def remaining_corridor(self):
        if self.active_corridor is None:
            return None
        _, _, x, y, heading, steer = self.active_corridor
        state_x, state_y, yaw, _ = self.state
        errors = np.hypot(x - state_x, y - state_y)
        start = int(np.argmin(errors))
        heading_error = math.atan2(math.sin(heading[start] - yaw), math.cos(heading[start] - yaw))
        if errors[start] > .18 or abs(heading_error) > .35:
            return None
        x, y, heading, steer = (values[start:] for values in (x, y, heading, steer))
        distance = np.r_[0., np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
        if distance[-1] < .65:
            return None
        clear = self.footprint_clearance(x, y, heading)
        start_clearance = float(self.footprint_clearance(state_x, state_y, yaw))
        if np.any(clear < required_clearance(start_clearance, distance)):
            return None
        print("CORRIDOR_REUSE", time.monotonic(), distance[-1], clear.min())
        return distance, clear, x, y, heading, steer

    def reference(self):
        points, arc = self.track
        x, y, yaw, speed = self.state
        nearest = np.argmin(np.sum((points[:-1, :2] - (x, y))**2, axis=1))
        position = arc[nearest]
        start_x, start_y, start_yaw, _ = points[nearest]
        lateral = -(x - start_x) * math.sin(start_yaw) + (y - start_y) * math.cos(start_yaw)
        corridor = self.remaining_corridor()
        if corridor is None:
            self.active_corridor = None
            clearance_distance, clearance, far_clear = self.reference_offset(
                points, arc, position, lateral, speed,
            )
            if min(clearance.min(), far_clear.min()) < .24:
                corridor = self.corridor_reference(points, arc, position, lateral, yaw)
                self.active_corridor = corridor
        if corridor is not None:
            clearance_distance, clearance = corridor[:2]
            speed_clearance = self.obstacle_clearance(*corridor[2:5])
        else:
            speed_clearance = self.offset_obstacle_clear
        if not OBSTACLE_ONLY_SPEED:
            speed_clearance = clearance
        clearance_speed = np.minimum(self.speed, .9 + 8. * np.maximum(speed_clearance - FOOTPRINT_RADIUS, 0.))
        target = np.empty(HORIZON)
        speeds = np.empty(HORIZON)
        start_position = position
        # Bound each target by the speed that can brake for upcoming curvature.
        braking = BRAKE_DECEL
        response_time = .22
        preview_distance = max(1.2, speed * response_time + speed**2 / (2. * braking))
        preview = np.linspace(0., preview_distance, 24)
        for i in range(HORIZON):
            stations = (position + preview) % arc[-1]
            curvature = np.abs(np.interp(stations, arc, points[:, 3]))
            corner_speed_sq = LAT_ACCEL / np.maximum(curvature, 1e-3)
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
            speed += float(np.clip(cruise - speed, -braking * DT, DRIVE_ACCEL * DT))
            position += speed * DT
            target[i] = position % arc[-1]
            speeds[i] = speed
        heading = yaw + np.arctan2(np.sin(points[:, 2] - yaw), np.cos(points[:, 2] - yaw))
        ref_yaw = np.interp(target, arc, heading)
        offset = self.avoidance_offset + (lateral - self.avoidance_offset) * np.exp(
            -np.cumsum(speeds) * DT / .55
        )
        if corridor is not None:
            distance, _, cx, cy, headings, steering = corridor
            advance = np.cumsum(speeds) * DT
            input_stations = np.r_[0., advance[:-1]]
            seed = np.column_stack((
                np.clip(np.interp(input_stations, distance, steering), -.4189, .4189),
                np.clip(np.diff(np.r_[self.state[3], speeds]) / DT, -3., 2.),
            )).astype(np.float32)
            print("NOMINAL", time.monotonic(), seed.tolist())
            tail = np.maximum(advance - distance[-1], 0.)
            return np.column_stack((
                np.interp(advance, distance, cx) + tail * np.cos(headings[-1]),
                np.interp(advance, distance, cy) + tail * np.sin(headings[-1]),
                np.interp(advance, distance, headings), speeds,
            )).astype(np.float32), seed
        return np.column_stack((
            np.interp(target, arc, points[:, 0]) - offset * np.sin(ref_yaw),
            np.interp(target, arc, points[:, 1]) + offset * np.cos(ref_yaw),
            ref_yaw,
            speeds,
        )).astype(np.float32), None

    def checked_tracker_path(self, corridor):
        distance, _, cx, cy, headings, _ = corridor
        stations = np.r_[np.arange(0., distance[-1], WAYPOINT_SPACING), distance[-1]]
        waypoints = np.column_stack((np.interp(stations, distance, cx),
                                    np.interp(stations, distance, cy)))
        for limit in (1.55, 1.45, 1.25, 1.05, .80):
            target_speed = min(limit, self.speed)
            accepted, smallest = tracker_rollout(
                self.clearance, self.origin, waypoints, stations, distance[-1],
                *map(float, self.state), self.tracker_steering, target_speed,
            )
            if accepted:
                print("TRACKER_ROLLOUT", time.monotonic(), distance[-1], smallest, target_speed)
                return np.column_stack((cx, cy, headings, np.full_like(cx, target_speed)))
        return None

    def update(self):
        msg = WpntArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        fresh = time.monotonic() - min(self.pose_time, self.scan_time) < MAX_AGE
        self.status = "sensor data missing or stale"
        if fresh and self.track is not None and self.map is not None and np.isfinite(self.state).all():
            self.clearance, self.origin = self.make_grid()
            self.corridor_alternates.clear()
            reference, nominal = self.reference()
            start = time.monotonic()
            path = self.solver.plan(self.state, reference, self.clearance, self.origin, nominal)
            if self.active_corridor is None:
                self.checked_corridor_active = False
            else:
                x, y, yaw, speed = self.state
                lookahead = (.25 + .21 * speed) * (.8 if self.footprint_clearance(x, y, yaw) < .45 else 1.)
                reachable = False
                if path is not None:
                    delta = path[:, :2] - (x, y)
                    reachable = bool(np.any((np.linalg.norm(delta, axis=1) >= lookahead)
                                            & (delta @ np.array([math.cos(yaw), math.sin(yaw)]) > 0)))
                corridor = self.remaining_corridor()
                short_exit = (corridor is not None and corridor[1].min() < .32
                              and (path is None or np.linalg.norm(
                                  path[-1, :2] - np.array([corridor[2][-1], corridor[3][-1]])) > .65))
                if self.checked_corridor_active and reachable and corridor is not None:
                    corridor_margin = float(corridor[1].min())
                    path_margin = float(self.footprint_clearance(*path[:, :3].T).min())
                    if corridor_margin >= .32 and path_margin >= .30 and path[:, 3].max() > 1.55:
                        # Resume the normal speed profile once both forward sweeps open.
                        # PP still applies its execution-arc and stopping-distance checks.
                        self.checked_corridor_active = False
                        print("TRACKER_RELEASE", time.monotonic(), corridor_margin, path_margin)
                if self.checked_corridor_active or not reachable or short_exit:
                    fallback = self.checked_tracker_path(corridor) if corridor is not None else None
                    if fallback is None:
                        for _, offset, alternate in sorted(self.corridor_alternates, key=lambda item: item[0]):
                            fallback = self.checked_tracker_path(alternate)
                            if fallback is not None:
                                self.active_corridor = alternate
                                self.avoidance_offset = offset
                                print("TRACKER_ALTERNATE", time.monotonic(), offset)
                                break
                    self.checked_corridor_active = fallback is not None
                    if fallback is not None:
                        path = fallback

            print("PLAN", time.monotonic(), *self.state,
                  time.monotonic()-start, self.avoidance_offset,
                  -1 if path is None else np.linalg.norm(np.diff(np.vstack((self.state, path))[:, :2], axis=0), axis=1).sum(),
                  self.footprint_clearance(*self.state[:3]))
            self.status = "MPPI rejected the predicted path"
            if path is not None:
                print("MPPI_PATH", time.monotonic(), float(np.min(self.footprint_clearance(*path[:, :3].T))), path.tolist())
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
        self.short_path = False
        self.stop_reason = None
        self.stop_since = time.monotonic()
        self.stop_logged = False
        self.last_steering = 0.0
        self.publisher = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.create_subscription(WpntArray, '/local_waypoints', self.on_path, 1)
        self.create_timer(0.025, self.update)

    def on_path(self, msg):
        now = time.monotonic()
        # Keep a previously approved short move through a transient solver miss.
        # The normal PP arc check still runs against the latest occupancy grid.
        if (not msg.wpnts and self.short_path and now - self.path_time < .30
                and self.planner.status == "MPPI rejected the predicted path"):
            print("SHORT_REUSE", now, now - self.path_time)
            return
        self.path = self.blend_path(msg.wpnts)
        self.path_time = now
        self.short_path = False
        if len(self.path) >= 2:
            first, last = self.path[0], self.path[-1]
            self.short_path = (
                math.hypot(last.x_m - first.x_m, last.y_m - first.y_m) <= .16
                and max(wp.vx_mps for wp in self.path) <= .30
            )

    def blend_path(self, waypoints):
        """Low-pass the MPPI path geometry between solutions to reduce steering jitter."""
        previous = self.path
        if not waypoints or not previous or len(previous) < 2:
            return waypoints
        new = np.array([(p.x_m, p.y_m) for p in waypoints])
        old = np.array([(p.x_m, p.y_m) for p in previous])
        # Distance from each new point to the previous polyline (nearest vertex is
        # adequate at the 0.1 m waypoint spacing).
        gaps = np.linalg.norm(new[:, None, :] - old[None, :, :], axis=2)
        nearest = np.argmin(gaps, axis=1)
        distance = gaps[np.arange(len(new)), nearest]
        # Only points the previous path also covers are compared; beyond its end
        # the new path is kept as is.
        covered = nearest < len(old) - 1
        if not np.any(covered) or distance[covered].max() > PATH_BLEND_DISTANCE:
            return waypoints
        blended = []
        for i, wp in enumerate(waypoints):
            out = Wpnt(id=wp.id, x_m=wp.x_m, y_m=wp.y_m, vx_mps=wp.vx_mps)
            if covered[i]:
                out.x_m = float((1 - PATH_BLEND_WEIGHT) * new[i, 0] + PATH_BLEND_WEIGHT * old[nearest[i], 0])
                out.y_m = float((1 - PATH_BLEND_WEIGHT) * new[i, 1] + PATH_BLEND_WEIGHT * old[nearest[i], 1])
            blended.append(out)
        return blended

    def stop(self, reason=None):
        print("STOP_CMD", time.monotonic(), reason)
        cmd = AckermannDriveStamped()
        if reason == "PP execution arc blocked":
            cmd.drive.steering_angle = self.last_steering
        self.publisher.publish(cmd)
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

    def braking_path_clear(self, planner, speed):
        x, y, yaw = map(float, planner.state[:3])
        steering = self.last_steering
        nodes = np.asarray([(p.x_m, p.y_m) for p in self.path])
        dt = .025
        distance = 0.
        minimum = math.inf
        index = 0
        start_clearance = float(planner.footprint_clearance(x, y, yaw))
        for step in range(220):
            clearance = planner.footprint_clearance(x, y, yaw)
            minimum = min(minimum, float(clearance))
            if clearance < required_clearance(start_clearance, distance) + .03:
                return False, distance, minimum
            if speed <= .02:
                return True, distance, minimum
            dx = nodes[index:, 0] - x
            dy = nodes[index:, 1] - y
            gaps = np.hypot(dx, dy)
            nearest = int(np.argmin(gaps))
            look = (.25 + .21 * speed) * (.8 if clearance < .45 else 1.)
            goals = np.flatnonzero((gaps[nearest:] >= look) &
                                   ((math.cos(yaw) * dx[nearest:] + math.sin(yaw) * dy[nearest:]) > 0.))
            if not goals.size:
                return False, distance, minimum
            target = nearest + int(goals[0])
            curvature = 2 * (-math.sin(yaw) * dx[target] + math.cos(yaw) * dy[target]) / gaps[target]**2
            desired = float(np.clip(math.atan(WHEELBASE * curvature), -.4189, .4189))
            if step * dt >= .22:
                steering += float(np.clip(desired - steering, -3.2 * dt, 3.2 * dt))
            traveled = speed * dt
            x += traveled * math.cos(yaw)
            y += traveled * math.sin(yaw)
            yaw += traveled * math.tan(steering) / WHEELBASE
            distance += traveled
            index += nearest
            if step * dt >= .22:
                speed = max(0., speed - BRAKE_DECEL * dt)
        return False, distance, minimum

    def update(self):
        planner = self.planner
        if not self.path or time.monotonic() - min(self.path_time, planner.pose_time, planner.scan_time) > MAX_AGE:
            self.stop(planner.status if not self.path else "stale path or sensors")
            return
        x, y, yaw, speed = planner.state
        lookahead = 0.25 + 0.21 * speed
        if planner.footprint_clearance(x, y, yaw) < .45:
            lookahead *= .8
        goal = next((p for p in self.path if math.hypot(p.x_m - x, p.y_m - y) >= lookahead), None)
        short_goal = goal is None
        if short_goal:
            goal = self.path[-1]
            lookahead = math.hypot(goal.x_m - x, goal.y_m - y)
            if speed > CREEP_SPEED or lookahead < .06:
                self.stop("no waypoint at PP lookahead")
                return
        if self.short_path and time.monotonic() - self.path_time >= .30:
            self.stop("short path expired")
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
        braking = BRAKE_DECEL
        response = .22
        check_speed = max(speed, min(goal.vx_mps, .45) if short_goal else goal.vx_mps)
        stopping_distance = check_speed * response + check_speed**2 / (2. * braking)
        distances = np.arange(0., max(lookahead, stopping_distance) + CELL, CELL)
        angles = yaw + curvature * distances
        if abs(curvature) < 1e-5:
            arc_x = x + distances * math.cos(yaw)
            arc_y = y + distances * math.sin(yaw)
        else:
            arc_x = x + (np.sin(angles) - math.sin(yaw)) / curvature
            arc_y = y + (math.cos(yaw) - np.cos(angles)) / curvature
        arc_clearance = planner.footprint_clearance(arc_x, arc_y, angles)
        start_clearance = float(arc_clearance[0])
        arc_required = required_clearance(start_clearance, distances)
        print("PP_ARC", time.monotonic(), float(x), float(y), float(speed),
              float(curvature), float(lookahead), float(np.min(arc_clearance)),
              float(np.min(np.hypot(np.array([w.x_m for w in self.path]) - x,
                                    np.array([w.y_m for w in self.path]) - y))),
              float(goal.x_m), float(goal.y_m))
        # Compare geometric sweeps on the very same grid, without affecting control.
        nodes = np.array([(p.x_m, p.y_m) for p in self.path])
        segments = np.diff(nodes, axis=0)
        lengths = np.linalg.norm(segments, axis=1)
        valid = lengths > 1e-6
        if np.any(valid):
            origins, vectors, lengths = nodes[:-1][valid], segments[valid], lengths[valid]
            arc = np.r_[0., np.cumsum(lengths)]
            fractions = np.clip(np.sum(((x, y) - origins) * vectors, axis=1) / lengths**2, 0., 1.)
            projections = origins + fractions[:, None] * vectors
            j = int(np.argmin(np.linalg.norm(projections - (x, y), axis=1)))
            start = arc[j] + fractions[j] * lengths[j]
            covered = min(stopping_distance, arc[-1] - start)
            station = start + np.r_[np.arange(0., covered, CELL), covered]
            ids = np.clip(np.searchsorted(arc, station, side="right") - 1, 0, len(lengths) - 1)
            xy = origins[ids] + ((station - arc[ids]) / lengths[ids])[:, None] * vectors[ids]
            headings = np.arctan2(vectors[ids, 1], vectors[ids, 0])
            path_clearance = planner.footprint_clearance(xy[:, 0], xy[:, 1], headings)
            first_arc = np.flatnonzero(arc_clearance < arc_required)
            first_path = np.flatnonzero(path_clearance < FOOTPRINT_RADIUS)
            print("BRAKE_SHADOW", time.monotonic(), x, y, stopping_distance, covered,
                  distances[first_arc[0]] if first_arc.size else -1.,
                  station[first_path[0]] - start if first_path.size else -1.,
                  float(path_clearance.min()))
        hazards = np.flatnonzero(arc_clearance < arc_required)
        if hazards.size and not short_goal:
            # Try shorter forward targets on this same path while keeping the full braking sweep.
            for ratio in (.80, .65):
                alternate = next((p for p in self.path
                                  if ratio * lookahead <= math.hypot(p.x_m - x, p.y_m - y) < lookahead), None)
                if alternate is None:
                    continue
                dx, dy = alternate.x_m - x, alternate.y_m - y
                if math.cos(yaw) * dx + math.sin(yaw) * dy <= 0:
                    continue
                alternate_curvature = np.clip(
                    2 * (-math.sin(yaw) * dx + math.cos(yaw) * dy) / (dx * dx + dy * dy),
                    -math.tan(.4189) / WHEELBASE, math.tan(.4189) / WHEELBASE,
                )
                alternate_speed = max(speed, alternate.vx_mps)
                length = max(lookahead, alternate_speed * response + alternate_speed**2 / (2 * braking))
                stations = np.arange(0., length + CELL, CELL)
                headings = yaw + alternate_curvature * stations
                if abs(alternate_curvature) < 1e-5:
                    alt_x, alt_y = x + stations * math.cos(yaw), y + stations * math.sin(yaw)
                else:
                    alt_x = x + (np.sin(headings) - np.sin(yaw)) / alternate_curvature
                    alt_y = y + (np.cos(yaw) - np.cos(headings)) / alternate_curvature
                margin = float(np.min(planner.footprint_clearance(alt_x, alt_y, headings)
                                      - required_clearance(start_clearance, stations)))
                if margin >= .02 and abs(alternate_curvature - curvature) * WHEELBASE <= .16:
                    # Confirm the initial steering transition as well as the new command arc.
                    previous = math.tan(self.last_steering) / WHEELBASE
                    transition = np.arange(0., max(CELL, speed * response) + CELL, CELL)
                    transition_yaw = yaw + previous * transition
                    if abs(previous) < 1e-5:
                        tx, ty = x + transition * math.cos(yaw), y + transition * math.sin(yaw)
                    else:
                        tx = x + (np.sin(transition_yaw) - np.sin(yaw)) / previous
                        ty = y + (np.cos(yaw) - np.cos(transition_yaw)) / previous
                    if np.any(planner.footprint_clearance(tx, ty, transition_yaw)
                              < required_clearance(start_clearance, transition)):
                        continue
                    curvature, goal = alternate_curvature, alternate
                    hazards = np.empty(0, dtype=int)
                    print("PP_ALTERNATE", time.monotonic(), ratio, margin)
                    break
        speed_bound = math.inf
        if hazards.size:
            obstacle_distance = distances[hazards[0]]
            if obstacle_distance <= math.ceil(lookahead / CELL) * CELL + 1e-8:
                self.stop("PP execution arc blocked")
                return
            available_distance = max(0., obstacle_distance - CELL)
            speed_bound = math.sqrt((braking * response)**2 + 2. * braking * available_distance) - braking * response
            if obstacle_distance >= lookahead + .45 and not short_goal:
                clear, travel, minimum = self.braking_path_clear(planner, check_speed)
                print("PATH_MARGIN", time.monotonic(), x, y, float(speed), obstacle_distance,
                      travel, minimum, int(clear), speed_bound, goal.vx_mps)
                if clear:
                    print("PP_BRAKE_PATH", time.monotonic(), obstacle_distance, travel, speed_bound)
                    speed_bound = min(goal.vx_mps, max(speed_bound, float(speed) + .10))


        self.stop_reason = None
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = math.atan(WHEELBASE * curvature)
        cmd.drive.speed = goal.vx_mps
        if short_goal:
            # The final waypoint can already be braking in a valid short plan.
            # Use its planned peak only for low-speed motion within the checked arc.
            cmd.drive.speed = min(max(wp.vx_mps for wp in self.path), .35)
        if cmd.drive.speed > speed_bound:
            print("EARLY_BRAKE", time.monotonic(), obstacle_distance, cmd.drive.speed, speed_bound)
            cmd.drive.speed = speed_bound
        self.last_steering = cmd.drive.steering_angle
        planner.tracker_steering = self.last_steering
        print("CMD", time.monotonic(), cmd.drive.speed, cmd.drive.steering_angle)
        self.publisher.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--solver', type=Path, default=Path('build/berlin_mppi/libberlin_mppi_solver.so'))
    parser.add_argument('--speed', type=float, default=.8)
    parser.add_argument('--drive', action='store_true', help='Publish simulated drive commands')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0. < args.speed <= 11.0:
        parser.error('--speed must be greater than 0 and at most 11.0 m/s')
    print("LIMITS", args.speed, LAT_ACCEL, BRAKE_DECEL, DRIVE_ACCEL, flush=True)
    # Compile the rollout before the ROS timers start.
    warmup_stations = np.array([0., 1.])
    tracker_rollout(np.ones((GRID_SIZE, GRID_SIZE), dtype=np.float32),
                    np.array([-1., -1.], dtype=np.float32),
                    np.column_stack((warmup_stations, np.zeros(2))), warmup_stations,
                    1., 0., 0., 0., .8, 0., .8)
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
