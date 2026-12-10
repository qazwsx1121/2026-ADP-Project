"""Compare the CasADi model with the gym's own single-track dynamics (offline).

Runs identical command sequences through f110_gym.vehicle_dynamics_st (RK4,
0.01 s, gym pid) and through vehicle_model.py, and reports the drift.
"""
import numpy as np

from f110_gym.envs.dynamic_models import pid, vehicle_dynamics_st
import vehicle_model as vm

p = vm.load_params()
args = tuple(p[k] for k in ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I', 's_min', 's_max',
                            'sv_min', 'sv_max', 'v_switch', 'a_max', 'v_min', 'v_max'))
DT = 0.01


def gym_step(x, steer_cmd, speed_cmd):
    accl, sv = pid(speed_cmd, steer_cmd, x[3], x[2], p['sv_max'], p['a_max'], p['v_max'], p['v_min'])
    u = np.array([sv, accl])
    k1 = vehicle_dynamics_st(x, u, *args)
    k2 = vehicle_dynamics_st(x + DT * k1 / 2, u, *args)
    k3 = vehicle_dynamics_st(x + DT * k2 / 2, u, *args)
    k4 = vehicle_dynamics_st(x + DT * k3, u, *args)
    return x + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4), u


def run(name, commands, clip):
    F = vm.rk4_step(vm.dynamics(p, clip_inputs=clip), DT)
    xg = np.zeros(7)
    xm = np.zeros(7)
    worst = np.zeros(7)
    for steer_cmd, speed_cmd in commands:
        xg_next, u = gym_step(xg, steer_cmd, speed_cmd)
        # Same inputs, but the steering-angle limit (applied inside the gym
        # dynamics) is reproduced by clipping the steering velocity at the bound.
        xm = np.array(F(xm, u)).ravel()
        xg = xg_next
        worst = np.maximum(worst, np.abs(xg - xm))
    print(f"{name:28s} clip={clip!s:5s} final pos err {np.hypot(*(xg - xm)[:2]):.4f} m | "
          f"max |err| X {worst[0]:.3f} Y {worst[1]:.3f} v {worst[3]:.3f} psi {worst[4]:.4f} "
          f"r {worst[5]:.4f} beta {worst[6]:.4f} | gym v_end {xg[3]:.2f}")


rng = np.random.default_rng(0)
T = 400  # 4 s
scenarios = {
    'accelerate straight': [(0.0, 9.0)] * T,
    'accelerate + full lock': [(0.0, 7.0)] * 150 + [(0.4189, 7.0)] * 250,
    'slalom 6 m/s': [(0.3 * np.sign(np.sin(i / 40)), 6.0) for i in range(T)],
    'hard brake in a turn': [(0.0, 8.0)] * 200 + [(0.3, 1.0)] * 200,
    'random commands': [(rng.uniform(-.42, .42), rng.uniform(0, 9)) for _ in range(T // 20) for _ in range(20)],
}
for name, commands in scenarios.items():
    run(name, commands, True)
