"""Single-track vehicle model of the F1TENTH Gym simulator, written in CasADi.

The equations mirror f110_gym/envs/dynamic_models.py (vehicle_dynamics_st,
steering_constraint, accl_constraints) and the parameters come from
stack_master/config/SIM/sim_params.yaml, which the gym bridge loads. The model
is used by the MPCC controller (formulation after Liniger et al., 2015,
https://github.com/alexliniger/MPCC, Apache-2.0).

State  x = [X, Y, delta, v, psi, r, beta]   (same order as the gym)
Input  u = [steering_velocity, acceleration]
"""
from pathlib import Path

import casadi as ca
import yaml

STATE_NAMES = ('X', 'Y', 'delta', 'v', 'psi', 'r', 'beta')
NX = 7
NU = 2
G = 9.81
# The gym switches to the kinematic model below 0.5 m/s.
KS_SWITCH = 0.5


def stack_root():
    """[1211_mpcc] race_stack root: the folder above this file (or its symlinked install location) holding stack_master."""
    import os
    here = Path(__file__)
    for base in (Path(os.environ.get('BERLIN_RACE_STACK', '')) if os.environ.get('BERLIN_RACE_STACK') else None,
                 here.absolute().parents[3], here.resolve().parents[3], Path.home() / 'forza_ws/race_stack'):
        if base is not None and (base / 'stack_master/config/SIM/sim_params.yaml').exists():
            return base
    return here.resolve().parents[3]


def load_params(path=None):
    if path is None:
        path = stack_root() / 'stack_master/config/SIM/sim_params.yaml'
    with open(path) as stream:
        return {key: float(value) for key, value in yaml.safe_load(stream).items()}


def accel_limit(v, p):
    """Upper acceleration bound of the gym (power limit above v_switch)."""
    return ca.if_else(v > p['v_switch'], p['a_max'] * p['v_switch'] / ca.fmax(v, 1e-3), p['a_max'])


def dynamics(p, clip_inputs=True, blend_width=0.0):
    """Return a CasADi function f(x, u) -> dx/dt for the gym single-track model.

    clip_inputs=True reproduces the gym's input constraints inside the model
    (for simulation). The optimizer uses clip_inputs=False and enforces the same
    limits as explicit constraints, which keeps the model differentiable.
    """
    x = ca.SX.sym('x', NX)
    u = ca.SX.sym('u', NU)
    X, Y, delta, v, psi, r, beta = (x[i] for i in range(NX))
    mu, C_Sf, C_Sr, lf, lr, h, m, I = (p[k] for k in ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I'))
    lwb = lf + lr

    # Input constraints of the gym. The optimizer also bounds these directly;
    # the clip keeps the model faithful when a solution sits on a bound.
    if clip_inputs:
        at_limit = ca.logic_or(ca.logic_and(delta >= p['s_max'], u[0] >= 0),
                               ca.logic_and(delta <= p['s_min'], u[0] <= 0))
        sv = ca.if_else(at_limit, 0, ca.fmin(ca.fmax(u[0], p['sv_min']), p['sv_max']))
        accel = ca.fmin(ca.fmax(u[1], -p['a_max']), accel_limit(v, p))
    else:
        sv = u[0]
        accel = u[1]

    # Kinematic branch (gym, |v| < 0.5).
    f_ks = ca.vertcat(
        v * ca.cos(psi),
        v * ca.sin(psi),
        sv,
        accel,
        v / lwb * ca.tan(delta),
        accel / lwb * ca.tan(delta) + v / (lwb * ca.cos(delta)**2) * sv,
        0,
    )
    # Dynamic branch (gym, |v| >= 0.5). v is floored to avoid the 1/v singularity.
    vd = ca.fmax(v, 0.3)
    front = G * lr - accel * h
    rear = G * lf + accel * h
    f_st = ca.vertcat(
        v * ca.cos(beta + psi),
        v * ca.sin(beta + psi),
        sv,
        accel,
        r,
        -mu * m / (vd * I * lwb) * (lf**2 * C_Sf * front + lr**2 * C_Sr * rear) * r
        + mu * m / (I * lwb) * (lr * C_Sr * rear - lf * C_Sf * front) * beta
        + mu * m / (I * lwb) * lf * C_Sf * front * delta,
        (mu / (vd**2 * lwb) * (C_Sr * rear * lr - C_Sf * front * lf) - 1) * r
        - mu / (vd * lwb) * (C_Sr * rear + C_Sf * front) * beta
        + mu / (vd * lwb) * C_Sf * front * delta,
    )
    if blend_width > 0:
        # Optimizer only: a smooth hand-over between the two models, since the
        # hard switch at 0.5 m/s stalls the NLP when starting from rest.
        weight = 0.5 * (1 + ca.tanh((ca.fabs(v) - KS_SWITCH) / blend_width))
        f = weight * f_st + (1 - weight) * f_ks
    else:
        f = ca.if_else(ca.fabs(v) < KS_SWITCH, f_ks, f_st)
    return ca.Function('f_st', [x, u], [f], ['x', 'u'], ['dx'])


def rk4_step(f, dt, steps=1):
    """Discrete step x_{k+1} = F(x_k, u_k) with `steps` RK4 sub-steps of dt/steps."""
    x = ca.SX.sym('x', NX)
    u = ca.SX.sym('u', NU)
    h = dt / steps
    xn = x
    for _ in range(steps):
        k1 = f(xn, u)
        k2 = f(xn + h / 2 * k1, u)
        k3 = f(xn + h / 2 * k2, u)
        k4 = f(xn + h * k3, u)
        xn = xn + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.Function('F', [x, u], [xn], ['x', 'u'], ['x_next'])


def gym_pid(speed_cmd, steer_cmd, speed, steer, p):
    """Python copy of f110_gym pid(): commands -> (acceleration, steering velocity)."""
    diff = steer_cmd - steer
    sv = (1 if diff > 0 else -1) * p['sv_max'] if abs(diff) > 1e-4 else 0.0
    vel_diff = speed_cmd - speed
    if speed > 0:
        kp = 10.0 * p['a_max'] / p['v_max'] if vel_diff > 0 else 10.0 * p['a_max'] / (-p['v_min'])
    else:
        kp = 2.0 * p['a_max'] / p['v_max'] if vel_diff > 0 else 2.0 * p['a_max'] / (-p['v_min'])
    return kp * vel_diff, sv
