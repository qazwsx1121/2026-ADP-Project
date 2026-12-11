"""Offline closed-loop test with obstacles: gym single-track model + synthetic LiDAR.

The LiDAR is ray-cast on the Berlin map with 0.30 m square obstacles drawn in;
the controller sees only that scan and its own pose estimate (the true pose
here, as the scan refinement is accurate to ~1-2 cm). Obstacle layouts are
taken from recorded runs. This replaces ROS runs for fast iteration; final
numbers always come from the ROS simulator.

Usage: python3 sim_offline_obs.py LAYOUT [laps] [key=value MpccConfig overrides]
LAYOUT: 'x1,y1;x2,y2;...' obstacle centers in map coordinates.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

import vehicle_model as vm
from mpcc import MPCC, MpccConfig, Track
from obstacles import ObstacleField
import obstacles
from sim_offline import gym_step, speed_command

ROOT = vm.stack_root()
MAP = ROOT / 'stack_master/maps/berlin'
SIM_DT = 0.01
SCAN_PERIOD = 0.025
OBSTACLE_SIZE = 0.30
p = vm.load_params()
import os
LATENCY = float(os.environ['LATENCY']) if os.environ.get('LATENCY') else None
DEBUG = tuple(map(float, os.environ['DEBUG'].split(','))) if os.environ.get('DEBUG') else None


class World:
    def __init__(self, centers):
        meta = yaml.safe_load(open(MAP / 'berlin.yaml'))
        img = np.array(Image.open(MAP / meta['image']).convert('L'))[::-1]
        self.res, self.origin = meta['resolution'], np.array(meta['origin'][:2])
        self.walls = (255 - img) / 255.0 > meta['occupied_thresh']
        self.occupied = self.walls.copy()
        # Obstacles: (x, y) or (x, y, yaw) squares of OBSTACLE_SIZE.
        self.set_boxes(centers)
        self.angles = -2.35 + 4.7 / 1079 * np.arange(1080)
        # Distance to the nearest wall for sphere tracing.
        from scipy.ndimage import distance_transform_edt
        self.wall_dist = distance_transform_edt(~self.walls) * self.res

    def set_boxes(self, centers):
        boxes = [tuple(c) + (0.0,) * (3 - len(c)) for c in centers]
        self.boxes = np.array(boxes, dtype=float).reshape(-1, 3)

    def blocked(self, px, py):
        col = ((px - self.origin[0]) / self.res).astype(int)
        row = ((py - self.origin[1]) / self.res).astype(int)
        ok = (col >= 0) & (col < self.occupied.shape[1]) & (row >= 0) & (row < self.occupied.shape[0])
        out = np.ones(px.shape, dtype=bool)
        out[ok] = self.occupied[row[ok], col[ok]]
        return out | self.in_box(px, py)

    def in_box(self, px, py):
        hit = np.zeros(np.shape(px), dtype=bool)
        for cx, cy, yaw in self.boxes:
            c, s = math.cos(yaw), math.sin(yaw)
            u = c * (px - cx) + s * (py - cy)
            v = -s * (px - cx) + c * (py - cy)
            hit |= (np.abs(u) <= OBSTACLE_SIZE / 2) & (np.abs(v) <= OBSTACLE_SIZE / 2)
        return hit

    def scan(self, x, y, yaw, max_range=10.0):
        lx, ly = x + 0.27 * math.cos(yaw), y + 0.27 * math.sin(yaw)
        a = yaw + self.angles
        dx, dy = np.cos(a), np.sin(a)
        # Walls: sphere tracing on the wall distance field (to within 1 cm).
        t = np.zeros(len(a))
        for _ in range(60):
            px, py = lx + t * dx, ly + t * dy
            col = np.clip(((px - self.origin[0]) / self.res).astype(int), 0, self.walls.shape[1] - 1)
            row = np.clip(((py - self.origin[1]) / self.res).astype(int), 0, self.walls.shape[0] - 1)
            d = self.wall_dist[row, col]
            step = np.where(d > 0.0, np.maximum(d - self.res, 0.01), 0.0)
            if not np.any((step > 0) & (t < max_range)):
                break
            t = np.minimum(t + step, max_range)
        # Obstacles: exact ray / rotated square intersection (slab method).
        h = OBSTACLE_SIZE / 2
        for cx, cy, oyaw in self.boxes:
            c, s = math.cos(oyaw), math.sin(oyaw)
            ox, oy = c * (lx - cx) + s * (ly - cy), -s * (lx - cx) + c * (ly - cy)
            ux, uy = c * dx + s * dy, -s * dx + c * dy
            with np.errstate(divide='ignore', invalid='ignore'):
                t1x, t2x = (-h - ox) / ux, (h - ox) / ux
                t1y, t2y = (-h - oy) / uy, (h - oy) / uy
            tmin = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
            tmax = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
            hit = (tmax >= tmin) & (tmax > 0) & np.isfinite(tmin)
            t = np.where(hit & (tmin > 0) & (tmin < t), tmin, t)
        return t

    def collision(self, x, y, yaw, speed=0.0):
        # The simulator's iTTC box: around the LiDAR (0.27 m ahead), half length
        # (lf + lr)/2, extended forward by the 5 ms iTTC threshold.
        half = (p['lf'] + p['lr']) / 2
        u = 0.27 + np.linspace(-half, half + 0.005 * speed, 13)
        v = np.linspace(-p['width'] / 2, p['width'] / 2, 5)
        uu, vv = np.meshgrid(u, v)
        px = x + math.cos(yaw) * uu - math.sin(yaw) * vv
        py = y + math.sin(yaw) * uu + math.cos(yaw) * vv
        col = ((px - self.origin[0]) / self.res).astype(int)
        row = ((py - self.origin[1]) / self.res).astype(int)
        if np.any(self.walls[row, col]):
            return 'wall'
        if np.any(self.in_box(px, py)):
            return 'obstacle'
        return None


def main():
    layout = [tuple(map(float, c.split(','))) for c in sys.argv[1].split(';') if c]
    laps = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    cfg = MpccConfig()
    for key, value in (a.split('=') for a in sys.argv[3:]):
        setattr(cfg, key, type(getattr(cfg, key))(value))
    print(run(layout, laps, cfg))


def run(layout, laps, cfg, schedule=None):
    """schedule: optional list of layouts, one per lap, switched at each line
    crossing like the race manager's per-lap redraw."""
    track = Track(MAP / 'global_waypoints.json')
    world = World(schedule[0] if schedule else layout)
    crossings = 0
    field = ObstacleField(track, MAP / 'berlin.yaml', cfg.half_width, cfg.half_length, cfg.footprint_offset,
                         cfg.boundary_margin, cfg.margin_speed)
    ctrl = MPCC(track, p, cfg)
    x = np.array([5.173, -10.030, 0.0, 0.0, -2.004, 0.0, 0.0])
    s = track.project(x[0], x[1])
    u_prev = np.zeros(3)
    steer_cmd = speed_cmd = 0.0
    t, next_scan, next_solve = 0.0, 0.0, 0.0
    last_signature = ()
    lap_start, lap_times, solve_ms, fails, crash = None, [], [], 0, None
    min_gap = np.inf
    plan = plan_t = pending = None
    while len(lap_times) < laps and t < 25 * laps and crash is None:
        if t >= next_scan:
            field.update(world.scan(x[0], x[1], x[4]), -2.35, 4.7 / 1079, (x[0], x[1], x[4]), t)
            next_scan += SCAN_PERIOD
        if pending is not None and t >= pending[2]:
            plan, plan_t, pending = pending[0], pending[1], None
        if t >= next_solve:
            # Real-time emulation: the solve starts from the state predicted
            # `lead` ahead by running the current plan, and its plan is applied
            # only once the computation time has passed in simulated time.
            lead = LATENCY if LATENCY is not None else 0.04
            x_pred = x.copy()
            for i in range(int(round(lead / SIM_DT))):
                if plan is not None:
                    kk = (t + i * SIM_DT - plan_t) / cfg.dt
                    sc = float(np.interp(kk + 0.03 / cfg.dt, np.arange(plan[0].shape[1]), plan[0][2]))
                    vc = speed_command(x_pred[3], float(plan[1][1, min(int(kk), plan[1].shape[1] - 1)]))
                else:
                    sc, vc = steer_cmd, speed_cmd
                x_pred = gym_step(x_pred, sc, vc)
            s = track.project(x_pred[0], x_pred[1], s)
            _, car_n = field.to_path(x_pred[None, :2])
            if t == 0.0 and obstacles.START_MERGE > 0:
                field.merge = (s, float(car_n[0]), obstacles.START_MERGE)
            corridor = field.corridor_function(s, float(car_n[0]), float(x_pred[3]))
            start = time.perf_counter()
            signature = field.signature()
            U, X, info = ctrl.solve(x_pred, s, u_prev, corridor, fresh=signature != last_signature)
            last_signature = signature
            elapsed = time.perf_counter() - start
            solve_ms.append(elapsed * 1e3)
            if LATENCY is not None:
                elapsed = LATENCY
            if info['ok']:
                u_prev = U[:, 0]
                pending = ((X, U), t + lead, t + elapsed)
            else:
                fails += 1
            next_solve = max(next_solve + cfg.dt, t + elapsed)
            if DEBUG and DEBUG[0] <= t <= DEBUG[1]:
                obs = [(round(o.s_min, 2), round(o.n_min, 2), round(o.n_max, 2), o.side)
                       for o in field.obstacles if o.confirmed]
                sb = X[vm.NX, 1:]
                low, high, nref, vcap = corridor(sb, X[3, 1:])
                _, n_pred = field.to_path(X[:2, 1:].T)
                print(f"t {t:.2f} x {x[0]:.2f},{x[1]:.2f} v {x[3]:.1f} s {s:.2f} n {float(car_n[0]):+.2f} "
                      f"ms {elapsed*1e3:.0f} {info['status'][:12]} relin {info.get('relinearizations')} obs {obs}")
                print("   pred n ", np.round(n_pred[:16], 2).tolist())
                print("   low    ", np.round(low[:16], 2).tolist())
                print("   high   ", np.round(high[:16], 2).tolist())
                print("   n_ref  ", np.round(nref[:16], 2).tolist())
                print("   v plan ", np.round(X[3, 1:17], 1).tolist())
                print("   v cap  ", np.round(np.minimum(vcap[:16], 99), 1).tolist(), 'caps', [tuple(round(v, 2) for v in c) for c in field.weave_caps])
        if plan is not None:
            k = (t - plan_t) / cfg.dt
            X, U = plan
            steer_cmd = float(np.interp(k + 0.03 / cfg.dt, np.arange(X.shape[1]), X[2]))
            speed_cmd = speed_command(x[3], float(U[1, min(int(k), U.shape[1] - 1)]))
        if DEBUG and DEBUG[0] <= t <= DEBUG[1]:
            _, nn = field.to_path(x[None, :2])
            print(f"  step t {t:.2f} n {float(nn[0]):+.3f} v {x[3]:.2f} steer {x[2]:+.3f} cmd steer {steer_cmd:+.3f} "
                  f"speed {speed_cmd:.2f} plan_t {plan_t if plan_t is None else round(plan_t, 2)}")
        s_before = track.project(x[0], x[1], s)
        x = gym_step(x, steer_cmd, speed_cmd)
        t += SIM_DT
        crash = world.collision(x[0], x[1], x[4], x[3])
        if len(world.boxes):
            min_gap = min(min_gap, float(np.min(np.hypot(world.boxes[:, 0] - x[0], world.boxes[:, 1] - x[1]))))
        s_after = track.project(x[0], x[1], s_before)
        if s_before > track.length - 1.0 and s_after < 1.0:
            crossings += 1
            if schedule and crossings >= 2:
                world.set_boxes(schedule[min(crossings - 1, len(schedule) - 1)])
            if lap_start is not None:
                lap_times.append(round(t - lap_start, 2))
            lap_start = t
    return (f"laps {lap_times} crash {crash} at ({x[0]:.2f},{x[1]:.2f}) t={t:.2f} | solve ms median "
            f"{np.median(solve_ms):.1f} p95 {np.percentile(solve_ms, 95):.1f} max {np.max(solve_ms):.0f} | "
            f"fails {fails}/{len(solve_ms)} | min center distance to obstacles {min_gap:.2f} m")


if __name__ == '__main__':
    main()
