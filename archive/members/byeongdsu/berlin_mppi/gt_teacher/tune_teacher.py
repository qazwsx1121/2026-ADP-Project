#!/usr/bin/env python3
"""Sequential Berlin optimization through the existing run_trial.py."""
import argparse
import csv
import fcntl
import hashlib
import json
import re
from pathlib import Path
import sqlite3
import shutil
import statistics
import time
import subprocess
import sys
import uuid

import optuna
import yaml

ROOT = Path(__file__).resolve().parent
EXPERIMENTS = ROOT.parent / "berlin-teacher-experiments"
BASE = EXPERIMENTS / "baseline"
RUNNER = BASE / "run_trial.py"
UPSTREAM = ROOT / "planner/local_planners/MPPI-Generic"
SPACE = {
    "lateral": (3.2, 4.4, .2, 3.6),
    "acceleration": (1.55, 2., .15, 1.85),
    "preview_braking": (1.4, 2.2, .2, 1.8),
    "clearance_floor": (.7, 1.1, .1, .9),
    "clearance_gain": (6., 10., 1., 8.),
    "corridor_speed": (1.45, 1.75, .1, 1.55),
    "release": (.05, .25, .05, .10),
    "lookahead_base": (.21, .29, .02, .25),
    "lookahead_gain": (.17, .25, .02, .21),
    "clearance_weight": (65., 105., 10., 85.),
    "collision_cost": (10000, 14000, 2000, 10000),
    "horizon": (28, 32, 2, 30),
}
DEFAULT = {key: values[-1] for key, values in SPACE.items()}
TOPICS = ("/scan", "/pf/pose/odom", "/global_waypoints", "/local_waypoints",
          "/drive", "/car_state/odom_GT", "/sim/obstacles",
          "/sim/obstacles/markers", "/vesc/sensors/imu/raw")
FIELDS = ("phase", "mode", "trial", "seed", "obstacles", "laps", "best_s", "total_s",
          "collisions", "stalled", "plan_median_ms", "solver_median_ms",
          "global", "curvature", "clearance", "pp_brake", "near_clearance", "status", "config", "path",
          "placed_per_lap", "gt_pose_age_median_ms", "gt_pose_age_p95_ms",
          "gt_layout_age_p95_ms", "collision_kind", "pp_blocked_cycles",
          "steering_reversals_per_min")


def replace(source, old, new, count=1):
    if source.count(old) != count:
        raise ValueError(f"Expected {count} copies of {old!r}")
    return source.replace(old, new)


def teacher_grid_source():
    return """    def make_grid(self):
        origin = self.state[:2] - GRID_SIZE * CELL / 2
        centers = (np.arange(GRID_SIZE) + .5) * CELL
        xs, ys = origin[0] + centers, origin[1] + centers
        info, map_data = self.map
        cols = np.floor((xs - info.origin.position.x) / info.resolution).astype(int)
        rows = np.floor((ys - info.origin.position.y) / info.resolution).astype(int)
        valid_x = (cols >= 0) & (cols < info.width)
        valid_y = (rows >= 0) & (rows < info.height)
        occupied = np.ones((GRID_SIZE, GRID_SIZE), dtype=bool)
        occupied[np.ix_(valid_y, valid_x)] = map_data[np.ix_(rows[valid_y], cols[valid_x])] != 0

        half_size = self.obstacle_half_size + CELL / 2
        extent = math.sqrt(2.) * half_size
        for ox, oy, heading in self.obstacles:
            left, right = np.searchsorted(xs, [ox - extent, ox + extent], side="left")
            bottom, top = np.searchsorted(ys, [oy - extent, oy + extent], side="left")
            right = min(right + 1, GRID_SIZE)
            top = min(top + 1, GRID_SIZE)
            dx = xs[None, left:right] - ox
            dy = ys[bottom:top, None] - oy
            cos_yaw, sin_yaw = math.cos(heading), math.sin(heading)
            local_x = cos_yaw * dx + sin_yaw * dy
            local_y = -sin_yaw * dx + cos_yaw * dy
            occupied[bottom:top, left:right] |= (np.abs(local_x) <= half_size) & (np.abs(local_y) <= half_size)
        return distance_transform_edt(~occupied).astype(np.float32) * CELL, origin

"""


def privileged_inputs(source, mode):
    old = """        self.state = np.array(
            [pose.position.x, pose.position.y, yaw_of(pose.orientation),
             max(msg.twist.twist.linear.x, 0.)], dtype=np.float32,
        )
        received = time.monotonic()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec"""
    new = """        received = time.monotonic()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        rate = msg.twist.twist.angular.z
        yaw = yaw_of(pose.orientation)
        if msg.header.frame_id != "map" or not -.02 <= age <= .20:
            return
        if not all(math.isfinite(v) for v in (pose.position.x, pose.position.y, vx, vy, rate, yaw)):
            return
        dt = min(max(age, 0.), .06)
        mid_yaw = yaw + .5 * rate * dt
        self.state = np.array([
            pose.position.x + dt * (vx * math.cos(mid_yaw) - vy * math.sin(mid_yaw)),
            pose.position.y + dt * (vx * math.sin(mid_yaw) + vy * math.cos(mid_yaw)),
            yaw + rate * dt, max(vx, 0.),
        ], dtype=np.float32)
        print("GT_STATE", received, stamp, age, vx, vy, rate, dt)"""
    source = replace(source, old, new)
    if mode == "gt-lidar":
        return replace(source, "'/pf/pose/odom'", "'/car_state/odom_GT'")
    source = replace(source, "from geometry_msgs.msg import PoseArray",
                     "from geometry_msgs.msg import PoseArray\nfrom visualization_msgs.msg import Marker, MarkerArray")
    source = replace(source, "        self.obstacles_time = -math.inf",
                     """        self.obstacles_time = -math.inf
        self.layout_stamp = -1
        self.marker_boxes = ()
        self.pending_layout = ()""")
    source = replace(source, "        self.create_timer(0.05, self.update)",
                     """        self.create_subscription(MarkerArray, '/sim/obstacles/markers', self.on_obstacle_markers, map_qos)
        self.create_timer(0.05, self.update)""")
    start = source.index("    def on_obstacles(")
    end = source.index("    def make_grid(", start)
    source = source[:start] + """    def on_obstacles(self, msg):
        if msg.header.frame_id != "map":
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if not -.02 <= age <= 2.5 or stamp <= self.layout_stamp:
            return
        poses = tuple((p.position.x, p.position.y, yaw_of(p.orientation)) for p in msg.poses)
        if not all(math.isfinite(v) for pose in poses for v in pose):
            return
        self.layout_stamp = stamp
        self.pending_layout = poses
        self.obstacles_time = -math.inf
        self.commit_layout()

    def on_obstacle_markers(self, msg):
        boxes = []
        for marker in msg.markers:
            if (marker.ns != "sim_obstacles" or marker.type != Marker.CUBE
                    or marker.action != Marker.ADD or marker.header.frame_id != "map"):
                continue
            stamp = marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec
            values = (marker.pose.position.x, marker.pose.position.y, marker.scale.x, marker.scale.y)
            if all(math.isfinite(v) for v in values) and min(values[2:]) > 0.:
                boxes.append((marker.id, stamp, *values))
        self.marker_boxes = tuple(sorted(boxes))
        self.commit_layout()

    def commit_layout(self):
        if self.layout_stamp < 0:
            return
        age = (self.get_clock().now().nanoseconds - self.layout_stamp) * 1e-9
        if not -.02 <= age <= 2.5:
            return
        boxes = self.marker_boxes
        if self.pending_layout:
            if len(boxes) != len(self.pending_layout):
                return
            for (x, y, _), (_, stamp, bx, by, _, _) in zip(self.pending_layout, boxes):
                if not 0 <= stamp - self.layout_stamp <= 100_000_000 or math.hypot(x - bx, y - by) > 1e-4:
                    return
        self.obstacles = tuple((*pose, sx, sy) for pose, (_, _, _, _, sx, sy)
                               in zip(self.pending_layout, boxes))
        self.obstacles_time = time.monotonic() - max(0., age)
        print("GT_LAYOUT", self.layout_stamp, age, len(self.obstacles))

""" + source[end:]
    source = replace(source, "        half_size = self.obstacle_half_size + CELL / 2\n"
                     "        for ox, oy, heading in self.obstacles:",
                     "        for ox, oy, heading, length, width in self.obstacles:\n"
                     "            half_x, half_y = length / 2 + CELL / 2, width / 2 + CELL / 2")
    return replace(source, "(np.abs(local_x) <= half_size) & (np.abs(local_y) <= half_size)",
                   "(np.abs(local_x) <= half_x) & (np.abs(local_y) <= half_y)")


def committed_corridor(source):
    source = replace(source, "    def corridor_reference(self, points, arc, position, lateral, yaw):",
                     "    def corridor_reference(self, points, arc, position, lateral, yaw, preview=None):")
    source = replace(source, "        distance = np.linspace(0., 4.2, 43)",
                     "        length = 4.2 if preview is None else preview\n"
                     "        distance = np.linspace(0., length, math.ceil(length / .10) + 1)")
    source = replace(source, "            [0., 1.15, 1.85, 2.45, 3.15, 4.2],",
                     "            np.array([0., 1.15, 1.85, 2.45, 3.15, 4.2]) * (length / 4.2),")
    source = replace(source, "        i = np.argmin(np.where(usable, scores, np.inf))", '''        i = np.argmin(np.where(usable, scores, np.inf))
        if preview is not None:
            ranked = np.flatnonzero(usable)
            ranked = ranked[np.argsort(scores[ranked])]
            left = ranked[passage[ranked] < -.1][:1]
            right = ranked[passage[ranked] > .1][:1]
            shortlist = sorted(set(np.r_[ranked[:2], left, right]), key=lambda j: scores[j])
            for index in shortlist:
                candidate = corridor_at(index)
                if self.checked_tracker_path(candidate) is not None:
                    self.avoidance_offset = float(passage[index])
                    print("GT_COMMIT", time.monotonic(), length, passage[index], clear[index].min())
                    return candidate
            print("GT_COMMIT_REJECT", time.monotonic(), length)
            return None''')
    source = replace(source, '        self.status = "waiting for sensor data"',
                     '        self.next_commit_check = -math.inf\n        self.status = "waiting for sensor data"')
    source = replace(source, "            if min(clearance.min(), far_clear.min()) < .24:", '''            now = time.monotonic()
            if self.obstacles and now >= self.next_commit_check:
                centers = np.asarray([obstacle[:2] for obstacle in self.obstacles])
                gaps = np.linalg.norm(centers[:, None] - points[None, :-1, :2], axis=2)
                ids = gaps.argmin(axis=1)
                ahead = (arc[ids] - position) % arc[-1]
                near = (ahead >= .45) & (ahead <= 4.5) & (gaps[np.arange(len(ids)), ids] < 1.05)
                if np.any(near):
                    length = max(4.2, float(ahead[near].max()) + 1.4)
                    self.next_commit_check = now + .55
                    corridor = self.corridor_reference(points, arc, position, lateral, yaw, length)
                    self.active_corridor = corridor
                    if corridor is not None:
                        self.checked_corridor_active = True
            if corridor is None and min(clearance.min(), far_clear.min()) < .24:''')
    return source


def recovery_corridor(source):
    source = replace(source, "from numba import njit",
                     "from numba import njit\nfrom teacher_recovery import search_corridor")
    source = replace(source, "steering, target_speed):",
                     "steering, target_speed, check_swept=False):")
    source = replace(source, "    smallest = math.inf\n    for _ in range(250):",
                     "    smallest = math.inf\n    swept = math.inf\n    for _ in range(250):")
    source = replace(source, """        if stations[index] >= end_station - .18:
            return True, smallest
        current = grid_clearance(grid, origin, x, y, yaw)
        if current < FOOTPRINT_RADIUS:
            return False, smallest""", """        current = grid_clearance(grid, origin, x, y, yaw)
        swept = min(swept, current)
        if current < FOOTPRINT_RADIUS:
            return False, smallest
        if stations[index] >= end_station - .18:
            return True, swept if check_swept else smallest""")
    source = replace(source, "    def checked_tracker_path(self, corridor):",
                     "    def checked_tracker_path(self, corridor, check_swept=False):")
    source = replace(source, "            target_speed = min(limit, self.speed)",
                     "            target_speed = min(limit, self.speed, .95 if check_swept else math.inf)")
    source = replace(source, "*map(float, self.state), self.tracker_steering, target_speed,",
                     "*map(float, self.state), self.tracker_steering, target_speed, check_swept,")
    source = replace(source, "            if accepted:\n",
                     "            if accepted and (not check_swept or smallest >= .21):\n")
    source = replace(source, "                    1., 0., 0., 0., .8, 0., .8)",
                     "                    1., 0., 0., 0., .8, 0., .8, True)\n"
                     "    tracker_rollout(np.ones((GRID_SIZE, GRID_SIZE), dtype=np.float32),\n"
                     "                    np.array([-1., -1.], dtype=np.float32),\n"
                     "                    np.column_stack((warmup_stations, np.zeros(2))), warmup_stations,\n"
                     "                    1., 0., 0., 0., .8, 0., .8, False)")
    source = replace(source, "                    self.active_corridor = corridor\n",
                     """                    if corridor is None and speed <= 1.45:
                        candidate = search_corridor(self.state, self.tracker_steering, points, arc,
                                                    position, self.footprint_clearance)
                        if candidate is not None and self.checked_tracker_path(candidate, check_swept=True) is not None:
                            corridor = candidate
                            print("GT_RECOVERY_CORRIDOR", now, candidate[0][-1], candidate[1].min())
                    self.active_corridor = corridor
""")
    return source


def persist_recovery(source):
    source = replace(source, "        self.next_commit_check = -math.inf",
                     "        self.recovery_active = False\n        self.next_commit_check = -math.inf")
    source = replace(source, "        if corridor is None:\n            self.active_corridor = None",
                     "        if corridor is None:\n            self.recovery_active = False\n            self.active_corridor = None")
    source = replace(source, "                    if corridor is None and speed <= 1.45:",
                     "                    if speed <= 1.45 and (corridor is None or corridor[1].min() < .26):")
    source = replace(source, '                            corridor = candidate\n                            print("GT_RECOVERY_CORRIDOR"',
                     "                            corridor = candidate\n                            self.recovery_active = True\n"
                     '                            print("GT_RECOVERY_CORRIDOR"')
    source = replace(source, "if corridor_margin >= .32 and path_margin >= .30",
                     "if not self.recovery_active and corridor_margin >= .32 and path_margin >= .30")
    source = replace(source, "self.checked_tracker_path(corridor) if corridor is not None else None",
                     "self.checked_tracker_path(corridor, check_swept=self.recovery_active) if corridor is not None else None")
    return replace(source, "        cmd.drive.speed = goal.vx_mps",
                   "        cmd.drive.speed = min(goal.vx_mps, .95) if planner.recovery_active else goal.vx_mps")


def proactive_recovery(source):
    source = replace(source, "        self.recovery_active = False\n        self.next_commit_check",
                     "        self.cluster_approach = False\n        self.recovery_active = False\n        self.next_commit_check")
    source = replace(source, "        corridor = self.remaining_corridor()\n        if corridor is None:",
                     """        self.cluster_approach = False
        if len(self.obstacles) >= 2:
            centers = np.asarray([obstacle[:2] for obstacle in self.obstacles])
            gaps = np.linalg.norm(centers[:, None] - points[None, :-1, :2], axis=2)
            ids = gaps.argmin(axis=1)
            ahead = (arc[ids] - position) % arc[-1]
            forward = np.sort(ahead[(ahead <= 5.5) & (gaps[np.arange(len(ids)), ids] < 1.1)])
            self.cluster_approach = bool(len(forward) >= 2 and forward[0] <= 3.4
                                         and forward[1] - forward[0] <= 2.8)
        corridor = self.remaining_corridor()
        if corridor is None:""")
    source = replace(source, "        if corridor is None:\n            self.recovery_active = False",
                     """        if self.cluster_approach and corridor is not None and not self.recovery_active:
            # Reconsider a marginal corridor before entering a multi-obstacle passage.
            if corridor[1].min() < .28:
                corridor = None
        if corridor is None:
            self.recovery_active = False""")
    source = replace(source, "                    if speed <= 1.45 and (corridor is None or corridor[1].min() < .26):",
                     """                    if speed <= 1.45 and (self.cluster_approach or corridor is None
                                          or corridor[1].min() < .26):""")
    return replace(source, "        cmd.drive.speed = min(goal.vx_mps, .95) if planner.recovery_active else goal.vx_mps",
                   """        command_cap = .95 if planner.recovery_active else (1.35 if planner.cluster_approach else math.inf)
        cmd.drive.speed = min(goal.vx_mps, command_cap)""")


def entry_checked_corridor(source):
    # Check the committed corridor using the actual incoming steering estimate.
    source = replace(source, "            ranked = ranked[np.argsort(scores[ranked])]",
                     "            margin_cost = 18. * np.maximum(.30 - clear.min(axis=1), 0.)**2\n"
                     "            ranked = ranked[np.argsort((scores + margin_cost)[ranked])]")
    source = replace(source, "            shortlist = sorted(set(np.r_[ranked[:2], left, right]), key=lambda j: scores[j])",
                     "            shortlist = sorted(set(np.r_[ranked[:3], left, right]),\n"
                     "                               key=lambda j: scores[j] + margin_cost[j])")
    source = replace(source, "                if self.checked_tracker_path(candidate) is not None:",
                     """                if candidate[1].min() < .23:
                    continue
                if self.checked_tracker_path(candidate, check_entry=True) is not None:""")
    source = replace(source, "    def checked_tracker_path(self, corridor):",
                     "    def checked_tracker_path(self, corridor, check_entry=False):")
    source = replace(source, "        for limit in (",
                     """        steer = self.tracker_steering
        if check_entry and self.state[3] > .4:
            steer = float(np.clip(math.atan(WHEELBASE * self.gt_yaw_rate / self.state[3]), -.4189, .4189))
        for limit in (""")
    source = replace(source, "*map(float, self.state), self.tracker_steering, target_speed,",
                     "*map(float, self.state), steer, target_speed,")
    source = replace(source, '            if accepted:\n                print("TRACKER_ROLLOUT"',
                     "            if accepted and (not check_entry or smallest >= .22):\n"
                     '                print("TRACKER_ROLLOUT"')
    return replace(source, "        self.pose_time = received",
                   "        self.gt_yaw_rate = rate\n        self.pose_time = received")


def rate_limited_pp(source, steering_rate):
    source = replace(source, "3.2 * elapsed_step", f"{steering_rate} * elapsed_step", 2)
    source = replace(source, "3.2 * dt", f"{steering_rate} * dt", 2)
    source = replace(source, "    def update(self):\n        planner = self.planner",
                     f"""    def command_curvature(self, curvature):
        dt = .05 if self.last_command_at is None else min(.05, time.monotonic() - self.last_command_at)
        angle = math.atan(WHEELBASE * curvature)
        step = {steering_rate} * dt
        angle = float(np.clip(angle, self.last_steering - step, self.last_steering + step))
        return math.tan(angle) / WHEELBASE

    def update(self):
        planner = self.planner""")
    source = replace(source, "        self.last_steering = 0.0",
                     "        self.last_steering = 0.0\n        self.last_command_at = None")
    source = replace(source, "        # Inspect the arc the tracker can actually execute",
                     "        curvature = self.command_curvature(curvature)\n"
                     "        # Inspect the arc the tracker can actually execute")
    source = replace(source, "                alternate_speed = max(speed, alternate.vx_mps)",
                     "                alternate_curvature = self.command_curvature(alternate_curvature)\n"
                     "                alternate_speed = max(speed, alternate.vx_mps)")
    return replace(source, "        self.last_steering = cmd.drive.steering_angle",
                   "        self.last_command_at = time.monotonic()\n"
                   "        self.last_steering = cmd.drive.steering_angle")


def direct_mppi_source(source):
    source = replace(source, "berlin_mppi_plan", "berlin_mppi_plan_direct", 3)
    source = replace(source, "ctypes.c_void_p, array,\n        ]", "ctypes.c_void_p, array, array,\n        ]")
    source = replace(source, "        output = np.empty((HORIZON, 4), dtype=np.float32)",
                     "        output = np.empty((HORIZON, 4), dtype=np.float32)\n"
                     "        self.first_control = np.full(2, np.nan, dtype=np.float32)")
    source = replace(source, "None if nominal is None else nominal.ctypes.data, output,",
                     "None if nominal is None else nominal.ctypes.data, output, self.first_control,")
    start = source.index("            if self.active_corridor is None:", source.index("    def update("))
    end = source.index('            print("PLAN",', start)
    source = source[:start] + """            self.direct_control = None
            if path is not None and result_control_valid(self.solver.first_control):
                self.direct_control = (time.monotonic(), *map(float, self.solver.first_control))
""" + source[end:]
    source = replace(source, '        self.status = "waiting for sensor data"',
                     '        self.direct_control = None\n        self.status = "waiting for sensor data"')
    source = replace(source, '        self.status = "sensor data missing or stale"',
                     '        self.direct_control = None\n        self.status = "sensor data missing or stale"')
    source = replace(source, "        self.pose_time = received",
                     "        self.gt_yaw_rate = rate\n        self.pose_time = received")
    start = source.index("class PurePursuit(Node):")
    end = source.index("def main():", start)
    source = source[:start] + """def result_control_valid(control):
    return bool(np.isfinite(control).all())


class DirectMPPI(Node):
    def __init__(self, planner):
        super().__init__("berlin_mppi_direct")
        self.planner = planner
        self.publisher = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        self.last_steering = 0.
        self.create_timer(.025, self.update)

    def send(self, steering, speed):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = steering
        cmd.drive.speed = speed
        self.publisher.publish(cmd)

    def stop(self, reason="shutdown"):
        print("STOP_CMD", time.monotonic(), reason)
        self.send(self.last_steering, 0.)

    def update(self):
        planner = self.planner
        control = planner.direct_control
        if control is None or time.monotonic() - min(control[0], planner.pose_time, planner.scan_time) > .15:
            self.stop("no fresh validated MPPI control")
            return
        _, steering, acceleration = control
        x, y, yaw, speed = map(float, planner.state)
        steering = float(np.clip(steering, -.4189, .4189))
        # Convert acceleration using the simulator's speed-servo proportional gains.
        gain = 4.755 if acceleration >= 0. else .951
        target = float(np.clip(speed + acceleration / gain, 0., planner.speed))
        effective = max(speed, target)
        actual_steer = (math.atan(WHEELBASE * planner.gt_yaw_rate / speed)
                        if speed > .4 else self.last_steering)
        actual_steer = float(np.clip(actual_steer, -.4189, .4189))
        # Verify a steering-limited reaction and braking trajectory for this command.
        dt, reaction, brake = .025, .22, 1.8
        v = effective
        for step in range(math.ceil((reaction + effective / brake) / dt) + 1):
            if planner.footprint_clearance(x, y, yaw) < FOOTPRINT_RADIUS:
                self.stop("direct stopping sweep blocked")
                return
            if v <= .02:
                break
            if step * dt >= reaction:
                actual_steer += float(np.clip(steering - actual_steer, -3.2 * dt, 3.2 * dt))
            x += v * dt * math.cos(yaw)
            y += v * dt * math.sin(yaw)
            yaw += v * dt * math.tan(actual_steer) / WHEELBASE
            if step * dt >= reaction:
                v = max(0., v - brake * dt)
        self.last_steering = steering
        print("CMD", time.monotonic(), target, steering)
        self.send(steering, target)


""" + source[end:]
    source = replace(source, "    tracker = PurePursuit(planner) if args.drive else None",
                     "    tracker = DirectMPPI(planner) if args.drive else None")
    start = source.index("    # Compile the rollout before the ROS timers start.")
    end = source.index("    solver = Solver", start)
    return source[:start] + source[end:]


def driver_source(mode, p):
    source = (BASE / ("gt.py" if mode == "gt" else "pf.py")).read_text()
    if mode == "gt" and p.get("privileged_inputs") and any(
        p.get(key) for key in ("cropped_grid", "exit_preview")
    ):
        raise ValueError("Archived grid and preview prototypes use the legacy obstacle representation")
    if mode == "gt" and p.get("cropped_grid"):
        start = source.index("    def make_grid(")
        end = source.index("    def footprint_clearance(", start)
        source = source[:start] + teacher_grid_source() + source[end:]
    if "REFERENCE_SPEED" not in source:
        measured = (BASE / "gt.py").read_text()
        start = measured.index("            if i == 0:\n")
        end = measured.index("            speed +=", start)
        source = replace(source, "            speed +=", measured[start:end] + "            speed +=")
        source = replace(source, "            cruise = min(self.speed, math.sqrt(np.min(corner_speed_sq + 2. * braking * braking_room)),\n                         math.sqrt(np.min(clearance_bound_sq)))",
                         "            curve_limit = math.sqrt(np.min(corner_speed_sq + 2. * braking * braking_room))\n"
                         "            obstacle_limit = math.sqrt(np.min(clearance_bound_sq))\n"
                         "            cruise = min(self.speed, curve_limit, obstacle_limit)")
    edits = [
        ("HORIZON = 30", f"HORIZON = {int(p['horizon'])}", 1),
        ("corner_speed_sq = 3.6", f"corner_speed_sq = {p['lateral']}", 1),
        ("1.85 * DT", f"{p['acceleration']} * DT", 1),
        ("braking = 1.8\n        response_time", f"braking = {p['preview_braking']}\n        response_time", 1),
        (".9 + 8. * np.maximum(clearance", f"{p['clearance_floor']} + {p['clearance_gain']} * np.maximum(clearance", 1),
        ("for limit in (1.55, 1.45, 1.25, 1.05, .80):",
         f"for limit in ({p['corridor_speed']}, 1.45, 1.25, 1.05, .80):", 1),
        ("path[:, 3].max() > 1.55", f"path[:, 3].max() > {p['corridor_speed']}", 1),
        ("float(speed) + .10", f"float(speed) + {p['release']}", 1),
        ("0.25 + 0.21 * speed", f"{p['lookahead_base']} + {p['lookahead_gain']} * speed", 1),
        (".25 + .21 * speed", f"{p['lookahead_base']} + {p['lookahead_gain']} * speed", 3),
        ("origin, nominal)\n            if self.active_corridor",
         'origin, nominal)\n            print("SOLVER_TIME", time.monotonic() - start)\n            if self.active_corridor', 1),
    ]
    if mode == "gt" and p.get("exit_preview"):
        edits.append((
            "        far_distance = distance[-1] + np.linspace(.05, 1.5, 16)",
            """        preview_end = distance[-1] + 1.5
        if self.obstacles:
            centers = np.asarray([(ox, oy) for ox, oy, _ in self.obstacles])
            gaps = np.linalg.norm(centers[:, None, :] - points[None, :-1, :2], axis=2)
            nearest = np.argmin(gaps, axis=1)
            ahead = (arc[nearest] - position) % arc[-1]
            on_route = (ahead <= 6.) & (gaps[np.arange(len(centers)), nearest] < 1.6)
            if np.any(on_route):
                preview_end = max(preview_end, float(ahead[on_route].max()) + 1.25)
        far_distance = np.linspace(distance[-1] + .05, preview_end, 36)""",
            1,
        ))
    if mode == "gt" and p.get("near_clearance_cap"):
        edits.append((
            '        print("COMMAND_LIMIT",', 
            '        # Taper command speed while the actual footprint is near occupancy.\n'
            '        current_margin = planner.footprint_clearance(x, y, yaw) - FOOTPRINT_RADIUS\n'
            '        previous_bound = speed_bound\n'
            '        speed_bound = min(speed_bound, .45 + 8. * max(0., float(current_margin)))\n'
            '        if speed_bound < min(previous_bound, cmd.drive.speed):\n'
            '            print("NEAR_CLEARANCE_LIMIT", time.monotonic(), float(current_margin), speed_bound)\n'
            '        print("COMMAND_LIMIT",',
            1,
        ))
        # Existing brake diagnostics reference this distance even when no arc hazard exists.
        edits.append(("        speed_bound = math.inf\n",
                      "        obstacle_distance = math.inf\n        speed_bound = math.inf\n", 1))
    for old, new, count in edits:
        source = replace(source, old, new, count)
    if mode == "gt" and p.get("commit_corridor"):
        source = committed_corridor(source)
    if p.get("privileged_inputs") and mode != "pf":
        source = privileged_inputs(source, mode)
        if p.get("fresh_gt_qos"):
            source = replace(source, "from rclpy.qos import ",
                             "from rclpy.qos import ReliabilityPolicy, ")
            source = replace(
                source, "self.create_subscription(Odometry, '/car_state/odom_GT', self.on_pose, 1)",
                "self.create_subscription(Odometry, '/car_state/odom_GT', self.on_pose, "
                "QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))",
            )
    if p.get("recovery_corridor"):
        if p.get("entry_checked_corridor") or not p.get("commit_corridor"):
            raise ValueError("Recovery requires the standard committed corridor")
        source = recovery_corridor(source)
        if p.get("persist_recovery"):
            source = persist_recovery(source)
            if p.get("proactive_recovery"):
                source = proactive_recovery(source)
    if p.get("entry_checked_corridor"):
        if mode != "gt" or not (p.get("privileged_inputs") and p.get("commit_corridor")):
            raise ValueError("Entry-checked corridor requires the synchronized GT committed corridor")
        source = entry_checked_corridor(source)
    if p.get("pp_steering_rate") is not None:
        rate = float(p["pp_steering_rate"])
        if not 0. < rate <= 3.2 or p.get("direct_mppi"):
            raise ValueError("PP steering rate must be positive and within the actuator limit")
        source = rate_limited_pp(source, rate)
    if p.get("direct_mppi"):
        if mode != "gt" or not p.get("privileged_inputs") or p.get("commit_corridor"):
            raise ValueError("Direct MPPI requires synchronized GT and excludes PP-checked commitment")
        source = direct_mppi_source(source)
    return source


def solver_source(p):
    source = (BASE / "solver/solver.cu").read_text()
    source = replace(source, "constexpr int horizon = 30;", f"constexpr int horizon = {int(p['horizon'])};")
    source = replace(source, "return 10000.0f;", f"return {float(p['collision_cost']):.1f}f;")
    source = replace(source, "85.0f * clearance_error", f"{float(p['clearance_weight']):.1f}f * clearance_error")
    if p.get("direct_mppi"):
        source = replace(source, 'extern "C" int berlin_mppi_plan(', 'extern "C" int berlin_mppi_plan_direct(')
        source = replace(source, "const float* nominal, float* output)",
                         "const float* nominal, float* output, float* first_control)")
        start = source.index("    if (nominal != nullptr && initial[3] > 0.2f)")
        end = source.index("    if (!clear && initial[3] > 0.2f)", start)
        source = source[:start] + source[end:]
        source = replace(source, "std::copy_n(path.data(), horizon * 4, output);",
                         "std::copy_n(path.data(), horizon * 4, output);\n"
                         "          std::copy_n(solver.controller.getControlSeq().data(), 2, first_control);", 3)
        start = source.index("      // Include finite, stop-ended samples")
        end = source.index("      return 0;", start)
        source = source[:start] + source[end:]
    return source


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def solver_for(p):
    if not p.get("direct_mppi") and all(p[k] == DEFAULT[k] for k in ("horizon", "collision_cost", "clearance_weight")):
        return BASE / "libberlin_mppi_solver.so"
    source = solver_source(p)
    head = subprocess.check_output(["git", "-C", UPSTREAM, "rev-parse", "HEAD"], text=True).strip()
    expected = (BASE / "mppi-generic-commit.txt").read_text().strip()
    if head != expected or subprocess.check_output(
        ["git", "-C", UPSTREAM, "status", "--porcelain", "--untracked-files=no"], text=True
    ).strip():
        raise RuntimeError("MPPI-Generic checkout must match the clean archived revision")
    key = hashlib.sha256((source + head + digest(BASE / "solver/bicycle.cuh")
                          + digest(BASE / "solver/CMakeLists.txt") + "sm86").encode()).hexdigest()[:20]
    cache = EXPERIMENTS / "solver-cache" / key
    lib = cache / "build/libberlin_mppi_solver.so"
    if not (cache / "ready").is_file() or not lib.is_file():
        src = cache / "src"
        src.mkdir(parents=True, exist_ok=True)
        link = cache / "MPPI-Generic"
        if not link.is_symlink():
            link.symlink_to(UPSTREAM, target_is_directory=True)
        for name in ("CMakeLists.txt", "bicycle.cuh", "smoke.cu"):
            (src / name).write_bytes((BASE / "solver" / name).read_bytes())
        (src / "solver.cu").write_text(source)
        with (cache / "build.log").open("w") as log:
            for command in (
                ["cmake", "-S", src, "-B", cache / "build", "-DCMAKE_CUDA_ARCHITECTURES=86",
                 "-DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc", "-DCMAKE_BUILD_TYPE=Release",
                 "-DMPPI_BUILD_TESTS=OFF", "-DMPPI_BUILD_EXAMPLES=OFF"],
                ["cmake", "--build", cache / "build", "--target", "berlin_mppi_solver", "-j", "4"],
            ):
                subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
        (cache / "ready").touch()
    return lib


def metrics(run, output):
    data = json.loads(next(run.glob("race_result*.json")).read_text())
    values = dict.fromkeys(("global", "curvature", "clearance", "pp_brake", "near_clearance"), 0)
    plan, solver, pose_age, layout_age, steering = [], [], [], [], []
    pp_blocks = 0
    for line in (run / "drive.log").open():
        fields = line.split()
        if fields[:1] == ["REFERENCE_SPEED"] and len(fields) == 7:
            limits = tuple(map(float, fields[3:6]))
            values[("global", "curvature", "clearance")[limits.index(min(limits))]] += 1
        elif fields[:1] == ["EARLY_BRAKE"] and fields[2] != "inf":
            values["pp_brake"] += 1
        elif fields[:1] == ["NEAR_CLEARANCE_LIMIT"]:
            values["near_clearance"] += 1
        elif fields[:1] == ["PLAN"] and len(fields) == 10:
            plan.append(float(fields[6]) * 1000)
        elif fields[:1] == ["SOLVER_TIME"]:
            solver.append(float(fields[1]) * 1000)
        elif fields[:1] == ["GT_STATE"]:
            pose_age.append(float(fields[3]) * 1000)
        elif fields[:1] == ["GT_LAYOUT"]:
            layout_age.append(float(fields[2]) * 1000)
        elif fields[:1] == ["CMD"] and len(fields) == 4:
            steering.append(tuple(map(float, fields[1:])))
        elif fields[:1] == ["STOP_CMD"] and fields[2:] == ["PP", "execution", "arc", "blocked"]:
            pp_blocks += 1
    clean = 0
    for lap in data["laps"]:
        if lap["total"] or lap["partial"]:
            break
        clean += 1
    placed = re.findall(r"lap \d+ \[.*?\]: (\d+) obstacles", (run / "manager.log").read_text())

    def p95(samples):
        return statistics.quantiles(samples, n=20, method="inclusive")[-1] if len(samples) > 1 else (
            samples[0] if samples else None
        )

    # Count rapid reversals of substantial steering changes while advancing.
    reversals = 0
    moving_time = 0.
    previous_delta = 0.
    previous_change = -float("inf")
    for (before, v0, a0), (now, v1, a1) in zip(steering, steering[1:]):
        gap, delta = now - before, a1 - a0
        if not 0 < gap <= .15 or min(v0, v1) < .5:
            previous_delta = 0.
            continue
        moving_time += gap
        if abs(delta) >= .035:
            reversals += int(previous_delta * delta < 0. and now - previous_change <= .25)
            previous_delta, previous_change = delta, now

    return dict(laps=clean, best_s=data["best_lap"], total_s=data["total_time"],
                pp_blocked_cycles=pp_blocks,
                steering_reversals_per_min=60 * reversals / moving_time if moving_time else None,
                placed_per_lap="/".join(placed),
                gt_pose_age_median_ms=statistics.median(pose_age) if pose_age else None,
                gt_pose_age_p95_ms=p95(pose_age), gt_layout_age_p95_ms=p95(layout_age),
                collision_kind="/".join(event["kind"] for event in data.get("collision_events", [])),
                collisions=data["collisions"]["total"],
                stalled=int("Stopped after 5 seconds" in output),
                plan_median_ms=statistics.median(plan) if plan else None,
                solver_median_ms=statistics.median(solver) if solver else None, **values)


def save(directory, row):
    with sqlite3.connect(directory / "runs.sqlite") as db:
        db.execute("CREATE TABLE IF NOT EXISTS runs (path TEXT PRIMARY KEY, payload TEXT NOT NULL)")
        db.execute("INSERT OR REPLACE INTO runs VALUES (?, ?)", (row["path"], json.dumps(row)))
        db.commit()
        records = [json.loads(payload) for payload, in db.execute("SELECT payload FROM runs ORDER BY rowid")]
    temporary = directory / "results.csv.tmp"
    with temporary.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, FIELDS)
        writer.writeheader()
        writer.writerows(records)
    temporary.replace(directory / "results.csv")


def legacy_reports(path, seed, count):
    """Reuse the existing CSV tools after the bag writer has closed."""
    metadata = yaml.safe_load((path / "bag/metadata.yaml").read_text())
    topics = metadata["rosbag2_bagfile_information"]["topics_with_message_count"]
    counts = {item["topic_metadata"]["name"]: item["message_count"] for item in topics}
    missing = [topic for topic in TOPICS if not counts.get(topic)]
    if missing:
        raise RuntimeError(f"Incomplete recording in {path}: {', '.join(missing)}")
    reports = path / "reports"
    reports.mkdir()
    case = f"seed-{seed}-obs-{count}"
    (reports / case).symlink_to(path / "result", target_is_directory=True)
    (reports / f"{case}-bag").symlink_to(path / "bag", target_is_directory=True)
    for name in ("summarize.py", "limit_counts.py"):
        script = reports / name
        shutil.copyfile(BASE / name, script)
        subprocess.run([sys.executable, script], check=True, stdout=subprocess.DEVNULL)


def stop(process):
    if process.poll() is None:
        process.send_signal(2)
        process.wait(timeout=35)


def execute(directory, mode, phase, number, parameters, seed, count, laps, record):
    path = directory / f"{phase}-{number}-{seed}-{count}-{uuid.uuid4().hex[:8]}"
    path.mkdir()
    row = dict(phase=phase, mode=mode, trial=number, seed=seed, obstacles=count,
               path=str(path), status="started")
    speed_cap = float(parameters.get("speed_cap", 6.2))
    if not 0. < speed_cap <= 8.:
        raise ValueError("Trial speed cap must be in (0, 8] m/s")
    config = dict(parameters, speed_cap=speed_cap, mode=mode, seed=seed, obstacles=count,
                  lap_target=laps, timeout_s=180, record_topics=list(TOPICS) if record else [],
                  mppi_dt=.05, mppi_samples=1024, mppi_lambda=2.0, mppi_alpha=1.0,
                  steering_limit=.4189, stopping_braking=1.8, stopping_response_s=.22,
                  footprint_radius=.19, braking_path_clearance=.22)
    row["config"] = json.dumps(config, sort_keys=True)
    (path / "config.json").write_text(row["config"] + "\n")
    save(directory, row)
    try:
        driver = path / "driver.py"
        source = driver_source(mode, parameters)
        compile(source, str(driver), "exec")
        driver.write_text(source)
        if parameters.get("recovery_corridor"):
            dependency = path / "teacher_recovery.py"
            shutil.copyfile(ROOT / dependency.name, dependency)
            config["recovery_source_sha256"] = digest(dependency)
        lib = solver_for(parameters)
        config.update(driver_sha256=digest(driver), solver_sha256=digest(lib), solver=str(lib),
                      source_baseline_sha256=digest(BASE / ("gt.py" if mode == "gt" else "pf.py")))
        row["config"] = json.dumps(config, sort_keys=True)
        (path / "config.json").write_text(row["config"] + "\n")
        info = subprocess.check_output(["ros2", "topic", "info", "/drive"], text=True)
        if "Publisher count: 0" not in info.splitlines():
            raise RuntimeError("Expected zero /drive publishers")
        with (path / "runner.log").open("w") as out, (path / "bag.log").open("w") as bag_log:
            recorder = None
            try:
                if record:
                    recorder = subprocess.Popen(["ros2", "bag", "record", "-o", path / "bag", *TOPICS],
                                                stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)
                    for _ in range(50):
                        if "Subscribed to topic '/scan'" in (path / "bag.log").read_text():
                            break
                        if recorder.poll() is not None:
                            raise RuntimeError("rosbag recorder exited before ready")
                        time.sleep(.2)
                    else:
                        raise RuntimeError("rosbag recorder did not subscribe to scan")
                process = subprocess.Popen([sys.executable, "-u", RUNNER, str(count), path / "result",
                                            str(speed_cap), str(laps), str(seed), driver, lib],
                                           cwd=ROOT, stdout=out, stderr=subprocess.STDOUT,
                                           start_new_session=True)
                try:
                    if process.wait() != 0:
                        raise RuntimeError(f"Existing runner failed; see {path / 'runner.log'}")
                finally:
                    stop(process)
            finally:
                if recorder is not None:
                    stop(recorder)
                    if not (path / "bag/metadata.yaml").is_file():
                        raise RuntimeError(f"Bag did not finalize: {path / 'bag.log'}")
        if record:
            legacy_reports(path, seed, count)
        row.update(metrics(path / "result", (path / "runner.log").read_text()), status="complete")
    except BaseException:
        row["status"] = "interrupted" if isinstance(sys.exc_info()[1], KeyboardInterrupt) else "error"
        raise
    finally:
        save(directory, row)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("gt", "gt-lidar", "pf"), required=True)
    parser.add_argument("--trials", type=int, default=0, help="Additional Optuna trials")
    parser.add_argument("--validate", action="store_true", help="Validate best completed trial")
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--privileged-inputs", action="store_true")
    parser.add_argument("--pp-lookahead", action="store_true",
                        help="Separate study for GT MPPI+PP with fixed 2.5 s horizon")
    parser.add_argument("--gt-speed", action="store_true",
                        help="GT MPPI+PP speed study based on the 2.0 s stable candidate")
    parser.add_argument("--gt-joint", action="store_true",
                        help="Joint GT MPPI+PP optimization with committed corridors")
    parser.add_argument("--validate-if-improved", action="store_true",
                        help="Validate only a qualifying PP candidate that improves on baseline")
    parser.add_argument("--smoke", action="store_true", help="One baseline trial, two laps, separate study")
    parser.add_argument("--short-laps", type=int, choices=(2, 3), default=2)
    parser.add_argument("--solver-search", action="store_true", help="Enable CUDA rebuild parameters")
    args = parser.parse_args()
    if args.trials < 0 or (args.smoke and (args.trials or args.validate or args.solver_search)) or not (
        args.smoke or args.trials or args.validate
    ):
        parser.error("Choose --smoke, --trials N and/or --validate")
    if args.pp_lookahead and (args.mode != "gt" or not args.privileged_inputs or args.solver_search or args.smoke):
        parser.error("--pp-lookahead requires --mode gt --privileged-inputs and fixed solver")
    if args.gt_joint and (args.mode != "gt" or not args.privileged_inputs or args.pp_lookahead or args.smoke):
        parser.error("--gt-joint requires --mode gt --privileged-inputs")
    if args.gt_speed and (args.mode != "gt" or not args.privileged_inputs or args.pp_lookahead
                          or args.gt_joint or args.solver_search or args.smoke):
        parser.error("--gt-speed requires --mode gt --privileged-inputs and a fixed solver")
    if args.validate_if_improved and not ((args.pp_lookahead or args.gt_joint or args.gt_speed) and args.validate):
        parser.error("--validate-if-improved requires a GT candidate study and --validate")
    smoothness_study = args.pp_lookahead or args.gt_joint or args.gt_speed
    subprocess.run(["sha256sum", "--check", "--status", "SHA256SUMS"], cwd=BASE, check=True)
    if not RUNNER.is_file():
        parser.error(f"Missing existing runner {RUNNER}")
    study_mode = f"{args.mode}-synced" if args.privileged_inputs else args.mode
    if args.pp_lookahead:
        study_mode += "-pp-lookahead"
    elif args.gt_joint:
        study_mode += "-joint"
    elif args.gt_speed:
        study_mode += "-speed"
    directory = EXPERIMENTS / f"{study_mode}-{'smoke' if args.smoke else 'tune'}"
    directory.mkdir(exist_ok=True)
    with (EXPERIMENTS / "sim.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        optimize = args.smoke or args.trials
        study = optuna.create_study(study_name=args.mode, storage=f"sqlite:///{directory / 'study.sqlite'}",
                                   direction="minimize", load_if_exists=True)
        policy = dict(short_laps=2 if args.smoke else args.short_laps, solver_search=args.solver_search,
                      tuning_seeds=[2047, 2031], validation_seeds=[2201, 2207] if args.gt_speed else [2026, 2111])
        old = study.user_attrs.get("policy")
        if old and optimize and old != policy:
            parser.error(f"Resume with the original study settings: {old}")
        if not old:
            study.set_user_attr("policy", policy)
        for stale in study.get_trials(states=(optuna.trial.TrialState.RUNNING,)):
            study.tell(stale.number, state=optuna.trial.TrialState.FAIL)
        if args.smoke or (optimize and not any(
            t.state in (optuna.trial.TrialState.COMPLETE, optuna.trial.TrialState.WAITING)
            for t in study.get_trials()
        )):
            if not study.get_trials(states=(optuna.trial.TrialState.WAITING,)):
                if args.gt_speed:
                    study.enqueue_trial(dict(DEFAULT, speed_cap=6.2))
                    study.enqueue_trial(dict(DEFAULT, speed_cap=6.8))
                    study.enqueue_trial(dict(DEFAULT, speed_cap=6.8, lateral=3.8,
                                             acceleration=2., preview_braking=2.))
                elif args.gt_joint:
                    study.enqueue_trial(dict(DEFAULT, horizon=50, release=.05, fresh_gt_qos=True))
                    study.enqueue_trial(dict(DEFAULT, horizon=40, release=.05, fresh_gt_qos=True))
                else:
                    study.enqueue_trial(dict(DEFAULT, fresh_gt_qos=False))
                if args.pp_lookahead:
                    study.enqueue_trial(dict(DEFAULT, lookahead_base=.27, lookahead_gain=.23))
                    study.enqueue_trial(dict(DEFAULT, lookahead_base=.23, lookahead_gain=.19))
                elif args.privileged_inputs and args.mode == "gt" and not args.smoke and not args.gt_joint and not args.gt_speed:
                    study.enqueue_trial(dict(DEFAULT, fresh_gt_qos=True), skip_if_exists=True)

        def objective(trial):
            parameters = dict(DEFAULT, privileged_inputs=args.privileged_inputs or args.mode == "gt-lidar")
            if smoothness_study:
                parameters.update(fresh_gt_qos=True, commit_corridor=True, horizon=50, release=.05)
            elif parameters["privileged_inputs"]:
                parameters["fresh_gt_qos"] = trial.suggest_categorical("fresh_gt_qos", [False, True])
            if args.gt_speed:
                parameters.update(horizon=40, release=.05)
                parameters["speed_cap"] = trial.suggest_float("speed_cap", 6.2, 7.4, step=.2)
            for name, (lo, hi, step, _) in SPACE.items():
                if args.gt_speed and name not in ("lateral", "acceleration", "preview_braking",
                                                  "clearance_floor", "clearance_gain"):
                    continue
                if args.pp_lookahead and name not in ("lookahead_base", "lookahead_gain"):
                    continue
                if args.gt_joint and name == "horizon":
                    parameters[name] = trial.suggest_categorical(name, [30, 40, 50])
                elif args.gt_joint or args.solver_search or name not in ("horizon", "clearance_weight", "collision_cost"):
                    parameters[name] = trial.suggest_float(name, lo, hi, step=step)
            trial.set_user_attr("applied_parameters", parameters)
            cases = [(2047, 3)] if args.smoke else [(2047, 5), (2031, 1), (2031, 3)]
            rows = [execute(directory, args.mode, "search", trial.number, parameters, seed, count,
                            policy["short_laps"], args.record) for seed, count in cases]
            if smoothness_study:
                trial.set_user_attr("qualified", all(
                    r["laps"] == policy["short_laps"] and r["collisions"] == 0 and not r["stalled"]
                    for r in rows
                ))
                trial.set_user_attr("steering_reversals_per_min", statistics.mean(
                    r["steering_reversals_per_min"] or 0. for r in rows
                ))
            return sum(10000 * r["collisions"] + 1000 * r["stalled"]
                       + 100 * (policy["short_laps"] - r["laps"])
                       + (r["total_s"] / r["laps"] if r["laps"] else 100)
                       + (.08 * (r["steering_reversals_per_min"] or 0.)
                          + .01 * r["pp_blocked_cycles"] if smoothness_study else 0.)
                       for r in rows) / len(rows)

        if optimize:
            study.optimize(objective, n_trials=1 if args.smoke else args.trials, n_jobs=1)
        if args.validate:
            best = study.best_trial
            if args.validate_if_improved:
                baseline = study.trials[0]
                if (best.number == baseline.number or not best.user_attrs.get("qualified")
                        or best.user_attrs["steering_reversals_per_min"]
                        > baseline.user_attrs.get("steering_reversals_per_min", float("inf"))):
                    print("No eligible lookahead improvement for the held-out evaluation.")
                    return
            parameters = best.user_attrs["applied_parameters"]
            done = set()
            if (directory / "runs.sqlite").exists():
                with sqlite3.connect(directory / "runs.sqlite") as db:
                    for payload, in db.execute("SELECT payload FROM runs"):
                        row = json.loads(payload)
                        if row["phase"] == "validation" and row["status"] == "complete" and row["trial"] == best.number:
                            done.add((row["seed"], row["obstacles"]))
            for seed in policy["validation_seeds"]:
                for count in (1, 3, 5):
                    if (seed, count) not in done:
                        execute(directory, args.mode, "validation", best.number, parameters, seed, count, 10, args.record)


if __name__ == "__main__":
    main()
