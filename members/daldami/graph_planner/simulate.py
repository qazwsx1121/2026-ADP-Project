"""Fast non-ROS screen using team Gym physics and noisy, simulated sensors."""

import argparse
import ast
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import types

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree
import yaml

from graph_planner import DistanceMap, GraphPlanner, Parameters, Reference


def load_gym(directory):
    for name, path in (("f110_gym", directory), ("f110_gym.envs", directory / "envs")):
        package = types.ModuleType(name)
        package.__path__ = [str(path)]
        sys.modules[name] = package
    from f110_gym.envs.base_classes import Simulator

    tree = ast.parse((directory / "envs/f110_env.py").read_text(encoding="utf-8"))
    model = next(ast.literal_eval(node.value) for node in ast.walk(tree)
                 if isinstance(node, ast.Assign) and isinstance(node.value, ast.Dict)
                 and any(isinstance(t, ast.Attribute) and t.attr == "params" for t in node.targets))
    return Simulator, model


def fixture(map_path, sim):
    metadata = yaml.safe_load((map_path / "berlin.yaml").read_text(encoding="utf-8"))
    with Image.open(map_path / metadata["image"]) as source:
        gray = source.convert("L")
    # One-bit map pixels must be expanded to 0/255 for the vendor raster loader.
    with tempfile.TemporaryDirectory() as temporary:
        yaml_file = Path(temporary) / "berlin.yaml"
        yaml_file.write_text(yaml.safe_dump(metadata), encoding="utf-8")
        gray.save(yaml_file.with_suffix(".png"))
        sim.set_map(str(yaml_file), ".png")
    free = np.flipud(np.array(gray)) > 128
    return free, float(metadata["resolution"]), metadata["origin"][:2]


class ScanMatcher:
    def __init__(self, start, free, resolution, origin):
        self.pose = start.copy()
        y, x = np.nonzero(binary_dilation(~free) & free)
        self.boundary = cKDTree((np.column_stack((x, y)) + 0.5) * resolution + origin)

    def estimate(self, beams, angles, velocity, yaw_rate, dt):
        self.pose[2] += yaw_rate * dt
        self.pose[:2] += dt * velocity * np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        ranges = beams[::6]
        valid = (ranges > 0.12) & (ranges < 7.0)
        directions = angles[::6][valid]
        ranges = ranges[valid]
        for _ in range(4):
            theta = self.pose[2] + directions
            relative = ranges[:, None] * np.column_stack((np.cos(theta), np.sin(theta)))
            world = self.pose[:2] + relative
            distances, matched = self.boundary.query(world)
            good = distances < 0.15
            if good.sum() < 20:
                break
            residual = self.boundary.data[matched[good]] - world[good]
            width = int(good.sum())
            jacobian = np.zeros((width, 2, 3))
            jacobian[:, 0, 0] = 1.0
            jacobian[:, 1, 1] = 1.0
            jacobian[:, 0, 2] = -relative[good, 1]
            jacobian[:, 1, 2] = relative[good, 0]
            correction = np.linalg.lstsq(jacobian.reshape(-1, 3), residual.reshape(-1), rcond=None)[0]
            self.pose += correction * 0.8
            if np.linalg.norm(correction) < 0.001:
                break
        return self.pose


def obstacle_layout(reference, start_s, clearance, count, rng):
    obstacles = []
    stations = []
    for _ in range(300):
        if len(obstacles) == count:
            break
        distance = rng.uniform(4.0, reference.length - 2.5)
        if any(min(abs(distance - previous), reference.length - abs(distance - previous)) < 3.2
               for previous in stations):
            continue
        center, _, normal = reference.frame(start_s + distance)
        point = center + rng.uniform(-0.30, 0.30) * normal
        if clearance(point) < 0.42:
            continue
        stations.append(distance)
        obstacles.append(point)
    if len(obstacles) != count:
        raise RuntimeError(f"Placed {len(obstacles)} of {count} obstacles")
    return np.asarray(obstacles).reshape(-1, 2)


def generate_scan(wall_scan, directions, sensor_position, obstacles):
    scan = np.asarray(wall_scan).copy()
    for obstacle in obstacles:
        offset = obstacle - sensor_position
        projection = directions @ offset
        discriminant = projection**2 - (offset @ offset - 0.22**2)
        mask = (projection > 0.0) & (discriminant >= 0.0)
        scan[mask] = np.minimum(scan[mask], projection[mask] - np.sqrt(discriminant[mask]))
    return scan


def hits_obstacle(state, obstacles, model):
    cos_yaw, sin_yaw = math.cos(state[4]), math.sin(state[4])
    local = (obstacles - state[:2]) @ np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]])
    excess = np.maximum(np.abs(local) - np.array([model["length"], model["width"]]) / 2, 0.0)
    return bool(np.any(np.linalg.norm(excess, axis=1) <= 0.22))


def run(gym, map_path, seed, obstacle_count, cfg, duration, lap_limit, diagnostics=False):
    simulator, model = load_gym(gym)
    sim = simulator(model, 1, seed)
    free, resolution, origin = fixture(map_path, sim)
    clearance = DistanceMap(free, resolution, origin)
    data = json.loads((map_path / "global_waypoints.json").read_text(encoding="utf-8"))
    xy = np.array([(p["x_m"], p["y_m"]) for p in data["global_traj_wpnts_iqp"]["wpnts"]])
    reference = Reference(xy[::2])
    start = np.array([0.50, 1.25, -0.70])
    start_s = reference.progress(start[:2])
    obstacles = obstacle_layout(reference, start_s, clearance, obstacle_count, np.random.default_rng(seed))
    rng = np.random.default_rng(seed + 955)
    estimate = ScanMatcher(start, free, resolution, origin)
    planner = GraphPlanner(reference, clearance, cfg)
    sim.reset(start[None, :])
    car = sim.agents[0]
    command = np.zeros((1, 2))
    obs = sim.step(command)
    angles = np.linspace(-car.fov / 2, car.fov / 2, car.num_beams)
    lap_times, compute_ms, position_errors = [], [], []
    stopped = 0
    last_s = start_s
    progress = 0.0
    lap_start = 0.0
    outcome = "time_limit"
    diagnostic_rows = []
    for step in range(round(duration / 0.01)):
        elapsed = (step + 1) * 0.01
        if step % 3 == 0:
            measured_heading = angles + car.state[4]
            direction = np.column_stack((np.cos(measured_heading), np.sin(measured_heading)))
            scan = generate_scan(obs["scans"][0], direction, car.state[:2], obstacles)
            velocity = max(0.0, float(car.state[3] + rng.normal(0, 0.05)))
            yaw_rate = float(car.state[5] + rng.normal(0, 0.05))
            pose = estimate.estimate(scan, angles, velocity, yaw_rate, 0.03 if step else 0.0)
            position_errors.append(np.linalg.norm(pose[:2] - car.state[:2]))
            valid = (scan > 0.1) & (scan < 8.0)
            theta = angles[valid] + pose[2]
            points = pose[:2] + scan[valid, None] * np.column_stack((np.cos(theta), np.sin(theta)))
            before = time.perf_counter()
            command[0] = planner.plan(pose[:2], pose[2], velocity, points)
            compute_ms.append((time.perf_counter() - before) * 1000)
            if diagnostics and step % 9 == 0:
                diagnostic_rows.append({"t": elapsed, "xy": pose[:2].tolist(), "speed": velocity,
                                        "command": command[0].tolist(), "path_length": len(planner.path),
                                        **planner.diagnostics})
        obs = sim.step(command)
        if hits_obstacle(car.state, obstacles, model) or obs["collisions"][0]:
            outcome = "obstacle_collision" if hits_obstacle(car.state, obstacles, model) else "wall_collision"
            break
        s = reference.progress(car.state[:2])
        progress += (s - last_s + reference.length / 2) % reference.length - reference.length / 2
        last_s = s
        if progress >= (len(lap_times) + 1) * reference.length - 1e-6:
            lap_times.append(round(elapsed - lap_start, 2))
            lap_start = elapsed
            if len(lap_times) >= lap_limit:
                outcome = "lap_limit"
                break
        stopped = stopped + 1 if step > 150 and car.state[3] < 0.03 else 0
        if stopped >= 300:
            outcome = "stalled"
            break
    result = {
        "seed": seed, "obstacles": obstacle_count, "obstacle_centers": obstacles.tolist(),
        "speed_cap": cfg.speed_cap, "wall_clearance": cfg.wall_clearance,
        "obstacle_clearance": cfg.obstacle_clearance, "wall_exit": cfg.wall_exit,
        "laps": len(lap_times), "best_lap": min(lap_times, default=None),
        "lap_times": lap_times, "outcome": outcome, "sim_seconds": elapsed,
        "lap_progress": round(progress / reference.length, 3), "last_xy": car.state[:2].tolist(),
        "last_command": command[0].tolist(), "last_path_points": len(planner.path),
        "planner_ms_p95": round(float(np.percentile(compute_ms, 95)), 3),
        "position_error_m_p95": round(float(np.percentile(position_errors, 95)), 3),
    }
    if diagnostics:
        result["diagnostics"] = diagnostic_rows
    return result


def main():
    arg = argparse.ArgumentParser()
    arg.add_argument("gym", type=Path)
    arg.add_argument("map", type=Path)
    arg.add_argument("--seed", type=int, required=True)
    arg.add_argument("--obstacles", type=int, choices=(0, 1, 3, 5), required=True)
    arg.add_argument("--speed", type=float, default=Parameters().speed_cap)
    arg.add_argument("--wall-margin", type=float, default=Parameters().wall_clearance)
    arg.add_argument("--obstacle-margin", type=float, default=Parameters().obstacle_clearance)
    arg.add_argument("--wall-exit", action="store_true")
    arg.add_argument("--seconds", type=int, default=180)
    arg.add_argument("--laps", type=int, default=10)
    arg.add_argument("--output", type=Path, required=True)
    arg.add_argument("--diagnostics", action="store_true")
    args = arg.parse_args()
    config = Parameters(speed_cap=args.speed, wall_clearance=args.wall_margin,
                        obstacle_clearance=args.obstacle_margin, wall_exit=args.wall_exit)
    result = run(args.gym.resolve(), args.map, args.seed, args.obstacles, config, args.seconds, args.laps, args.diagnostics)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "diagnostics"}), flush=True)


if __name__ == "__main__":
    main()
