"""Local multilayer path search and Pure Pursuit for the Berlin simulator."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter1d
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class Parameters:
    speed_cap: float = 5.8
    lateral_accel: float = 5.4
    braking_accel: float = 4.0
    wheelbase: float = 0.3302
    steering_limit: float = 0.4189
    wall_clearance: float = 0.275
    obstacle_clearance: float = 0.31
    wall_exit: bool = False


class DistanceMap:
    def __init__(self, free, resolution, origin):
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)
        self.distances = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * resolution

    def __call__(self, points):
        pixels = np.floor((points - self.origin) / self.resolution).astype(int)
        cols, rows = np.moveaxis(pixels, -1, 0)
        ny, nx = self.distances.shape
        valid = (cols >= 0) & (cols < nx) & (rows >= 0) & (rows < ny)
        return np.where(valid, self.distances[rows.clip(0, ny - 1), cols.clip(0, nx - 1)], 0.0)


class Reference:
    def __init__(self, xy):
        xy = np.asarray(xy, dtype=float)
        if np.linalg.norm(xy[0] - xy[-1]) > 1e-6:
            xy = np.vstack((xy, xy[:1]))
        xy = xy[np.r_[True, np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-6]]
        lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        s = np.r_[0.0, np.cumsum(lengths)]
        xy[-1] = xy[0]
        self.length = float(s[-1])
        self.spline = CubicSpline(s, xy, bc_type="periodic")
        self.arc = np.linspace(0, self.length, math.ceil(self.length / 0.05), endpoint=False)
        self.tree = cKDTree(self.spline(self.arc))

    def frame(self, s):
        s = np.asarray(s) % self.length
        tangents = self.spline(s, 1)
        normals = np.stack((-tangents[..., 1], tangents[..., 0]), axis=-1)
        normals /= np.linalg.norm(normals, axis=-1, keepdims=True)
        return self.spline(s), tangents, normals

    def progress(self, xy):
        return float(self.arc[self.tree.query(xy)[1]])


class GraphPlanner:
    def __init__(self, reference, distance_map, parameters=Parameters()):
        self.reference = reference
        self.distance_map = distance_map
        self.parameters = parameters
        self.offsets = np.arange(-1.65, 1.651, 0.15)
        self.layers = np.arange(1, 19) * 0.35
        delta = self.offsets[:, None] - self.offsets[None, :]
        self.edge_cost = np.where(np.abs(delta) < 0.32, 0.9 * delta**2, np.inf)
        self.edge_from, self.edge_to = np.nonzero(np.isfinite(self.edge_cost))
        self.previous_path = None
        self.path = np.empty((0, 2))
        self.diagnostics = {}

    def obstacle_points(self, scan_world):
        # Mapped wall returns and single-beam outliers do not make a new obstacle.
        if len(scan_world) < 3:
            return np.empty((0, 2))
        lateral_gaps = np.linalg.norm(np.diff(scan_world, axis=0), axis=1)
        adjacent = (lateral_gaps[:-1] < 0.16) | (lateral_gaps[1:] < 0.16)
        points = scan_world[1:-1][adjacent]
        return points[self.distance_map(points) > 0.18]

    def plan(self, xy, yaw, speed, scan_world):
        cfg = self.parameters
        s = self.reference.progress(xy)
        origin, tangent, normal = self.reference.frame(s)
        d0 = (xy - origin) @ normal
        heading = np.array([math.cos(yaw), math.sin(yaw)])
        slope = np.clip((heading @ normal) / max(0.4, heading @ tangent), -0.8, 0.8)
        center, _, normals = self.reference.frame(s + self.layers)
        world = center[:, None] + self.offsets[None, :, None] * normals[:, None]
        wall = self.distance_map(world)
        obstacles = self.obstacle_points(scan_world)
        tree = cKDTree(obstacles) if len(obstacles) else None
        obstacle = tree.query(world)[0] if tree else np.full(wall.shape, np.inf)
        valid = (wall >= cfg.wall_clearance) & (obstacle >= cfg.obstacle_clearance)
        cost = (0.20 * self.offsets[None, :]**2 + 2.1 * np.maximum(0.59 - wall, 0.0)**2
                + 7.0 * np.maximum(0.99 - obstacle, 0.0)**2)

        edge_midpoints = (world[:-1, self.edge_from] + world[1:, self.edge_to]) * 0.5
        edge_safe = self.distance_map(edge_midpoints) >= cfg.wall_clearance
        if tree:
            edge_safe &= tree.query(edge_midpoints)[0] >= cfg.obstacle_clearance
        if self.previous_path is not None:
            prev_s, prev_d = self.previous_path
            forward = (s - prev_s) % self.reference.length
            if forward <= 1.0:
                prior = np.interp(forward + self.layers, np.r_[0.0, self.layers], prev_d)
                persistence = np.exp(-self.layers / 3.2)[:, None]
                cost += 1.15 * persistence * (self.offsets[None, :] - prior[:, None])**2

        initial_delta = self.offsets - d0
        reachable = np.abs(initial_delta - 0.35 * slope) <= 0.27
        accumulated = np.where(valid[0] & reachable, cost[0] + 2.0 * initial_delta**2, np.inf)
        nearest_hit = float(tree.query(xy)[0]) if tree else math.inf
        self.diagnostics = {
            "d0": float(d0), "obstacle_points": len(obstacles), "nearest_hit": nearest_hit if tree else -1.0,
            "first_reachable": int(reachable.sum()), "first_safe": int((reachable & valid[0]).sum()),
            "start_width": [float(x) for x in obstacle[0, reachable]],
        }
        if not np.isfinite(accumulated).any():
            self.path = np.empty((0, 2))
            self.previous_path = None
            return 0.0, 0.0

        parents = []
        count = len(self.offsets)
        for index in range(1, len(self.layers)):
            total = accumulated[:, None] + self.edge_cost
            total[self.edge_from, self.edge_to] += np.where(edge_safe[index - 1], 0.0, np.inf)
            if index >= 2:
                incoming = self.offsets - self.offsets[parents[-1]]
                outgoing = self.offsets[None, :] - self.offsets[:, None]
                total += 5.0 * (incoming[:, None] - outgoing)**2
            best_previous = total.argmin(axis=0)
            next_cost = np.where(valid[index], total[best_previous, np.arange(count)] + cost[index], np.inf)
            if not np.isfinite(next_cost).any():
                break
            parents.append(best_previous)
            accumulated = next_cost

        selected = [int(accumulated.argmin())]
        for parent in reversed(parents):
            selected.append(int(parent[selected[-1]]))
        lateral = np.r_[d0, self.offsets[selected[::-1]]]
        self.diagnostics["lateral_targets"] = lateral[1:7].tolist()
        self.previous_path = (s, np.pad(lateral, (0, len(self.layers) + 1 - len(lateral)), mode="edge"))

        path_s = np.r_[0.0, self.layers[:len(selected)]]
        samples = np.arange(0.10, path_s[-1] + 1e-6, 0.10)
        middle, _, sample_normals = self.reference.frame(s + samples)
        smooth_lateral = gaussian_filter1d(lateral, sigma=0.65, mode="nearest")
        smooth_lateral[0] = d0
        path = middle + np.interp(samples, path_s, smooth_lateral)[:, None] * sample_normals
        wall_limits = cfg.wall_clearance
        wall_exit = cfg.wall_exit and nearest_hit > 0.58 and float(self.distance_map(xy)) < cfg.wall_clearance + 0.04
        if wall_exit:
            # A quantized wall margin may already include the estimated pose.
            # Allow a short low-speed join only when it reaches full clearance.
            wall_limits = np.interp(samples, [0.0, 0.36], [0.195, cfg.wall_clearance])
        safe = self.distance_map(path) >= wall_limits
        if tree:
            safe &= tree.query(path)[0] >= cfg.obstacle_clearance
        if not np.all(safe):
            path = middle + np.interp(samples, path_s, lateral)[:, None] * sample_normals
            safe = self.distance_map(path) >= wall_limits
            if tree:
                safe &= tree.query(path)[0] >= cfg.obstacle_clearance
        blocked = np.flatnonzero(~safe)
        length = int(blocked[0]) if blocked.size else len(path)
        path = path[:length]
        self.path = path
        if not len(path):
            return 0.0, 0.0

        offsets = path - xy
        ranges = np.linalg.norm(offsets, axis=1)
        close_obstacle = np.clip((2.7 - nearest_hit) / 1.9, 0.0, 1.0)
        lookahead = np.clip(0.54 + (0.19 - 0.10 * close_obstacle) * speed, 0.52, 1.58)
        goals = np.flatnonzero((ranges >= lookahead) & (offsets @ heading > 0))
        goal = int(goals[0]) if goals.size else int(np.argmax(offsets @ heading))
        sideways = offsets[goal] @ np.array([-heading[1], heading[0]])
        command = math.atan2(2 * cfg.wheelbase * sideways, max(ranges[goal]**2, 0.01))
        steering = np.clip(command, -cfg.steering_limit, cfg.steering_limit)

        path_distance = samples[length - 1]
        corner_speed = cfg.speed_cap
        if length >= 9:
            smoothed = gaussian_filter1d(path, 2.2, axis=0, mode="nearest")
            first = smoothed[4:-2] - smoothed[2:-4]
            second = smoothed[6:] - smoothed[4:-2]
            cross = first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0]
            denom = np.linalg.norm(first, axis=1) * np.linalg.norm(second, axis=1) * np.linalg.norm(first + second, axis=1)
            curvature = 2 * np.abs(cross) / np.maximum(denom, 1e-5)
            speed2 = cfg.lateral_accel / np.maximum(curvature, 0.01)
            corner_speed = math.sqrt(float(np.min(speed2 + 2 * cfg.braking_accel * samples[4:length-2])))
        steering_speed = math.sqrt(cfg.lateral_accel / max(abs(math.tan(steering)) / cfg.wheelbase, 0.01))
        stopping_speed = math.sqrt(2 * cfg.braking_accel * max(path_distance - 0.36, 0.0))
        avoidance_speed = cfg.speed_cap - close_obstacle * max(cfg.speed_cap - 2.45, 0.0)
        if wall_exit:
            avoidance_speed = min(avoidance_speed, 1.05)
        return float(steering), min(cfg.speed_cap, corner_speed, steering_speed, stopping_speed, avoidance_speed)
