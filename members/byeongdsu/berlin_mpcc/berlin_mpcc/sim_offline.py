"""Offline closed-loop test: MPCC driving the gym single-track model on Berlin.

No ROS, no sensors: the controller sees the true state. This measures the
best case lap time, solve time and track-bound violations before integration.
Usage: python3 sim_offline.py [laps] [key=value config overrides ...]
"""
import sys
import time
from pathlib import Path

import numpy as np

from f110_gym.envs.dynamic_models import pid, vehicle_dynamics_st
import vehicle_model as vm
from mpcc import MPCC, MpccConfig, Track

ROOT = Path(__file__).resolve().parents[3]
p = vm.load_params()
ARGS = tuple(p[k] for k in ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I', 's_min', 's_max',
                            'sv_min', 'sv_max', 'v_switch', 'a_max', 'v_min', 'v_max'))
SIM_DT = 0.01


def gym_step(x, steer_cmd, speed_cmd):
    accl, sv = pid(speed_cmd, steer_cmd, x[3], x[2], p['sv_max'], p['a_max'], p['v_max'], p['v_min'])
    u = np.array([sv, accl])
    k1 = vehicle_dynamics_st(x, u, *ARGS)
    k2 = vehicle_dynamics_st(x + SIM_DT * k1 / 2, u, *ARGS)
    k3 = vehicle_dynamics_st(x + SIM_DT * k2 / 2, u, *ARGS)
    k4 = vehicle_dynamics_st(x + SIM_DT * k3, u, *ARGS)
    return x + SIM_DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def load_wall_check():
    """Collision test of the true car rectangle against the Berlin occupancy map."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load(open(ROOT / 'stack_master/maps/berlin/berlin.yaml'))
    img = np.array(Image.open(ROOT / 'stack_master/maps/berlin' / meta['image']).convert('L'))[::-1]
    occupied = (255 - img) / 255.0 > meta['occupied_thresh']
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    half_l, half_w = p['length'] / 2, p['width'] / 2
    u = np.linspace(-half_l, half_l, 13)
    v = np.linspace(-half_w, half_w, 5)
    body = np.array([(a, b) for a in u for b in v])

    def hits(x, y, yaw):
        c, s_ = np.cos(yaw), np.sin(yaw)
        px = x + c * body[:, 0] - s_ * body[:, 1]
        py = y + s_ * body[:, 0] + c * body[:, 1]
        col = ((px - ox) / res).astype(int)
        row = ((py - oy) / res).astype(int)
        return bool(np.any(occupied[np.clip(row, 0, occupied.shape[0] - 1), np.clip(col, 0, occupied.shape[1] - 1)]))
    return hits


def speed_command(v, accel):
    """Invert the gym speed P controller for a desired acceleration."""
    kp = 10.0 * p['a_max'] / p['v_max'] if accel > 0 else 10.0 * p['a_max'] / (-p['v_min'])
    return max(0.0, v + accel / kp)


def main():
    laps = int(sys.argv[1]) if len(sys.argv) > 1 else 2
    overrides = dict(a.split('=') for a in sys.argv[2:])
    cfg = MpccConfig()
    for key, value in overrides.items():
        setattr(cfg, key, type(getattr(cfg, key))(value))
    track = Track(ROOT / 'stack_master/maps/berlin/global_waypoints.json')
    ctrl = MPCC(track, p, cfg)
    x = np.array([5.173, -10.030, 0.0, 0.0, -2.004, 0.0, 0.0])
    s = track.project(x[0], x[1])
    progress = 0.0
    u_prev = np.zeros(3)
    steer_cmd = speed_cmd = 0.0
    every = int(round(cfg.dt / SIM_DT))
    t = 0.0
    lap_start, lap_times, solve_ms, fails, worst = None, [], [], 0, 0.0
    steer_log = []
    wall_hit = load_wall_check()
    wall_steps = 0
    max_lat_acc = 0.0
    while len(lap_times) < laps and t < 40 * laps:
        if int(round(t / SIM_DT)) % every == 0:
            s = track.project(x[0], x[1], s)
            start = time.perf_counter()
            U, X, info = ctrl.solve(x, s, u_prev)
            solve_ms.append((time.perf_counter() - start) * 1e3)
            if not info['ok']:
                fails += 1
            u_prev = U[:, 0]
            steer_cmd = float(X[2, 1])
            speed_cmd = speed_command(x[3], float(U[1, 0]))
            steer_log.append(steer_cmd)
        s_before = track.project(x[0], x[1], s)
        x = gym_step(x, steer_cmd, speed_cmd)
        t += SIM_DT
        if wall_hit(x[0], x[1], x[4]):
            wall_steps += 1
        max_lat_acc = max(max_lat_acc, abs(x[3] * x[5]))
        s_after = track.project(x[0], x[1], s_before)
        ds = (s_after - s_before + track.length / 2) % track.length - track.length / 2
        progress += ds
        # Track-bound violation of the footprint (approximate: lateral offset only).
        i = np.searchsorted(track.s, s_after)
        psi_r = np.interp(s_after, track.s, track.psi)
        xr, yr = np.interp(s_after, track.s, track.x), np.interp(s_after, track.s, track.y)
        lateral = -np.sin(psi_r) * (x[0] - xr) + np.cos(psi_r) * (x[1] - yr)
        dl, dr = track.lateral_bounds(s_after)
        worst = max(worst, lateral + cfg.half_width - dl, -lateral + cfg.half_width - dr)
        del i
        # Lap timing from the first crossing of s = 0.
        if s_before > track.length - 1.0 and s_after < 1.0:
            if lap_start is not None:
                lap_times.append(round(t - lap_start, 2))
            lap_start = t
    steer = np.array(steer_log)
    reversals = np.sum(np.diff(np.sign(np.diff(steer))[np.abs(np.diff(steer)) > .01]) != 0) / max(t, 1e-3)
    print(f"laps {lap_times} | solve ms median {np.median(solve_ms):.1f} p95 {np.percentile(solve_ms, 95):.1f} "
          f"max {np.max(solve_ms):.1f} | failed solves {fails}/{len(solve_ms)} | "
          f"worst boundary violation {worst:+.3f} m | wall-contact steps {wall_steps} | "
          f"max lateral acc {max_lat_acc:.1f} m/s2 | steer reversals {reversals:.2f}/s | "
          f"top speed {cfg.v_max}")


if __name__ == '__main__':
    main()
