"""Model Predictive Contouring Control for the Berlin F1TENTH simulator.

Formulation after A. Liniger, A. Domahidi, M. Morari, "Optimization-based
autonomous racing of 1:43 scale RC cars", 2015 (reference implementation
https://github.com/alexliniger/MPCC, Apache-2.0): maximize progress along a
reference path while penalizing contouring and lag error, subject to the
vehicle model and track constraints.

Own changes for this system:
- the vehicle model is the gym's own single-track model (vehicle_model.py),
  validated against f110_gym with zero error;
- inputs are the gym's actuator rates (steering velocity, acceleration) with the
  gym's limits, converted to steering/speed commands for /drive;
- the lateral bounds are per-stage parameters, so an obstacle corridor chosen by
  the local planner can narrow the track for each prediction step.
"""
import hashlib
import json
import math
import os
import time
import subprocess
from pathlib import Path
from dataclasses import dataclass, field

import casadi as ca
import numpy as np

import vehicle_model as vm


SPEED_CAP_BRAKE = 0.7
BODY_AHEAD = 0.50   # base_link to the front of the collision box (0.435 m) plus speed reach [m]   # fraction of a_max assumed when a speed cap must be reached


@dataclass
class MpccConfig:
    horizon: int = 30
    dt: float = 0.05
    rk4_substeps: int = 2
    # Cost weights (contouring, lag, progress reward, input and input-rate penalties).
    q_contour: float = 2.0
    q_lag: float = 200.0
    q_progress: float = 1.0
    r_steer_rate: float = 0.05
    r_accel: float = 0.002
    r_d_steer_rate: float = 0.01
    r_d_accel: float = 0.001
    q_slip: float = 5.0
    # Track constraint: footprint half width plus a margin, soft with a large slack penalty.
    # Collision footprint of the simulator: its iTTC check measures the scan
    # (from the LiDAR, 0.27 m ahead of base_link) against a box of half width
    # width/2 and half length (lf + lr)/2 = 0.165 m around the LiDAR; 0.035 m
    # of the half length covers the 5 ms iTTC threshold at ~7 m/s.
    half_width: float = 0.1016
    half_length: float = 0.165
    footprint_offset: float = 0.27
    ttc_time: float = 0.005        # the iTTC check reaches v * ttc_time further ahead
    margin_speed: float = 0.006    # boundary margin grows by this per m/s
    boundary_margin: float = 0.04
    slack_linear: float = 1000.0
    slack_quadratic: float = 10000.0
    v_max: float = 12.0
    progress_speed_max: float = 13.0
    model_blend_width: float = 0.1
    max_relinearizations: int = 2
    relinearize_tolerance: float = 1.0
    relinearize_budget: float = 0.035   # no further re-linearization after this solve time [s]
    max_iter: int = 100                 # [1211_mpcc] IPOPT iteration limit (a failed solve took up to 0.2 s)
    compiled: bool = True     # ahead-of-time C code for the NLP functions (cached .so)
    solver: str = 'ipopt'
    solver_options: dict = field(default_factory=dict)
    # [1211_mpcc] a warm-started solve can settle on the standstill local optimum (the car
    # stops for good with nothing blocking it): when the car is slow and the plan makes no
    # progress, solve once more from the raceline rollout with the cold solver.
    standstill_speed: float = 0.5
    standstill_progress: float = 0.1
    # [1211_mpcc] start ramp: for start_ramp_time s after the first solve the speed cap is
    # start_speed + start_accel * t. Right after launch the PF pose can lag the car; a full-throttle
    # start then steered into the wall (2 of 32 ROS runs crashed within 0.35 s of the start).
    start_ramp_time: float = 2.0
    start_speed: float = 1.0
    start_accel: float = 2.0


class Track:
    """Closed reference path parameterized by arc length (two laps for wrap-around)."""

    def __init__(self, waypoints_path, key='global_traj_wpnts_iqp'):
        points = json.load(open(waypoints_path))[key]['wpnts']
        x = np.array([p['x_m'] for p in points])
        y = np.array([p['y_m'] for p in points])
        if math.hypot(x[-1] - x[0], y[-1] - y[0]) < 1e-6:
            points = points[:-1]
            x, y = x[:-1], y[:-1]
        psi = np.unwrap([p['psi_rad'] for p in points])
        d_left = np.array([p['d_left'] for p in points])
        d_right = np.array([p['d_right'] for p in points])
        speed = np.array([p['vx_mps'] for p in points])
        seg = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
        s = np.r_[0., np.cumsum(seg)[:-1]]
        self.length = float(np.sum(seg))
        turn = psi[-1] + np.angle(np.exp(1j * (psi[0] - psi[-1]))) - psi[0]  # heading gain per lap
        # Three copies (previous, current, next lap) so any s in [0, 2L) interpolates smoothly.
        self.s = np.r_[s - self.length, s, s + self.length, s + 2 * self.length]
        tile = lambda a: np.r_[a, a, a, a]
        self.x, self.y = tile(x), tile(y)
        self.psi = np.r_[psi - turn, psi, psi + turn, psi + 2 * turn]
        self.d_left, self.d_right, self.speed = tile(d_left), tile(d_right), tile(speed)
        self.lap_points = np.column_stack((x, y))
        self.lap_s = s

        def interp(name, values):
            return ca.interpolant(name, 'linear', [self.s.tolist()], values.tolist())
        self.fx, self.fy, self.fpsi = interp('x', self.x), interp('y', self.y), interp('psi', self.psi)
        self.fdl, self.fdr = interp('dl', self.d_left), interp('dr', self.d_right)

    def project(self, x, y, s_guess=None, window=3.0):
        """Arc length of the nearest raceline point (searched near s_guess if given)."""
        pts, s = self.lap_points, self.lap_s
        if s_guess is not None:
            ds = (s - s_guess + self.length / 2) % self.length - self.length / 2
            mask = np.abs(ds) < window
            if np.any(mask):
                pts, s = pts[mask], s[mask]
        i = int(np.argmin(np.sum((pts - (x, y))**2, axis=1)))
        # Refine on the segment to the next point.
        j = (np.searchsorted(self.lap_s, s[i]) + 1) % len(self.lap_s)
        a, b = self.lap_points[np.searchsorted(self.lap_s, s[i])], self.lap_points[j]
        seg = b - a
        t = float(np.clip(np.dot((x, y) - a, seg) / max(np.dot(seg, seg), 1e-9), 0, 1))
        return (s[i] + t * math.sqrt(np.dot(seg, seg))) % self.length

    def lateral_bounds(self, s):
        return np.interp(s, self.s, self.d_left), np.interp(s, self.s, self.d_right)

    def body_bounds(self, s):
        """Track half-widths that hold over the whole car body: the minimum over
        [s, s + BODY_AHEAD]. The body extends ahead of base_link, and where the
        track narrows (e.g. a hairpin exit) the width at base_link is too wide
        for the front corners."""
        if not hasattr(self, '_body_dl'):
            step = float(np.median(np.diff(self.s)))
            w = max(1, int(round(BODY_AHEAD / step)))
            idx = np.arange(len(self.s))[:, None] + np.arange(w + 1)[None, :]
            idx = np.minimum(idx, len(self.s) - 1)
            self._body_dl, self._body_dr = self.d_left[idx].min(axis=1), self.d_right[idx].min(axis=1)
        return np.interp(s, self.s, self._body_dl), np.interp(s, self.s, self._body_dr)


BUILD_DIR = Path(os.environ.get('BERLIN_MPCC_BUILD', Path(__file__).resolve().parent / 'build'))


def compiled_nlp(nlp, solver, options):
    """Path of a shared library with the NLP's C code (objective, constraints,
    derivatives), generated and compiled once per distinct problem.

    The interpreted SX functions spend most of a solve in Hessian and Jacobian
    evaluation; compiled code halves the solve time. Compiling takes about two
    minutes, so the library is cached under BUILD_DIR keyed by a hash of the
    problem and built ahead of time by build_solver.py.
    """
    key = hashlib.sha1(ca.Function('nlp', [nlp['x'], nlp['p']], [nlp['f'], nlp['g']]).serialize().encode())
    name = f'mpcc_nlp_{key.hexdigest()[:12]}'
    library = BUILD_DIR / f'{name}.so'
    if not library.exists():
        BUILD_DIR.mkdir(parents=True, exist_ok=True)
        generator = ca.nlpsol('generator', solver, nlp, options)
        cwd = os.getcwd()
        try:
            os.chdir(BUILD_DIR)
            generator.generate_dependencies(f'{name}.c')
            subprocess.run(['gcc', '-O1', '-fPIC', '-shared', f'{name}.c', '-o', f'{name}.so.tmp', '-lm'], check=True)
            os.replace(f'{name}.so.tmp', f'{name}.so')
            os.remove(f'{name}.c')
        finally:
            os.chdir(cwd)
    return str(library)


class MPCC:
    NX = vm.NX + 1      # vehicle state + progress s
    NU = vm.NU + 1      # steering velocity, acceleration, progress speed

    def __init__(self, track, params, config=None):
        self.track = track
        self.p = params
        self.cfg = config or MpccConfig()
        self._build()
        self.warm = None

    def _build(self):
        """Build the NLP with SX expressions and a linearized reference per stage.

        As in Liniger's MPCC, the reference point of stage k is the path point at
        the previous solution's progress s_bar_k, extended along the tangent:
        r(s) ~ r(s_bar) + t(s_bar) (s - s_bar). This removes table lookups from
        the NLP; the per-stage values are parameters refreshed every solve.
        """
        c, p = self.cfg, self.p
        N, nx, nu = c.horizon, self.NX, self.NU
        f = vm.dynamics(p, clip_inputs=False, blend_width=c.model_blend_width)
        F = vm.rk4_step(f, c.dt, c.rk4_substeps)
        self.F_guess = vm.rk4_step(vm.dynamics(p, clip_inputs=True), c.dt, c.rk4_substeps)
        X = ca.SX.sym('X', nx, N + 1)
        U = ca.SX.sym('U', nu, N)
        S = ca.SX.sym('slack', N)
        P0 = ca.SX.sym('x0', nx)
        Pu = ca.SX.sym('u_prev', nu)
        Pref = ca.SX.sym('ref', 7, N)   # x_r, y_r, psi_r, s_bar, n_low, n_high, n_ref
        g, lbg, ubg = [], [], []

        def add(expr, low, high):
            g.append(expr)
            lbg.append(low)
            ubg.append(high)

        add(X[:, 0] - P0, [0.] * nx, [0.] * nx)
        cost = 0
        for k in range(N):
            xk, uk = X[:, k], U[:, k]
            nxt = F(xk[:vm.NX], uk[:2])
            add(X[:vm.NX, k + 1] - nxt, [0.] * vm.NX, [0.] * vm.NX)
            add(X[vm.NX, k + 1] - xk[vm.NX] - c.dt * uk[2], [0.], [0.])
            add(uk[1] - vm.accel_limit(xk[3], p), [-ca.inf], [0.])
            xn = X[:, k + 1]
            xr, yr, pr, sb, low, high, n_ref = (Pref[i, k] for i in range(7))
            ds = xn[vm.NX] - sb
            dx = xn[0] - (xr + ca.cos(pr) * ds)
            dy = xn[1] - (yr + ca.sin(pr) * ds)
            e_contour = ca.sin(pr) * dx - ca.cos(pr) * dy
            e_lag = -ca.cos(pr) * dx - ca.sin(pr) * dy
            lateral = -e_contour
            heading_error = xn[4] - pr
            reach = 0.5 * c.ttc_time * xn[3]           # iTTC box grows forward with speed
            extent = c.half_width * ca.cos(heading_error) + (c.half_length + reach) * ca.sqrt(ca.sin(heading_error)**2 + 1e-4)
            center = lateral + (c.footprint_offset + reach) * ca.sin(heading_error)
            margin = c.boundary_margin + c.margin_speed * xn[3]
            add(center + extent + margin - high - S[k], [-ca.inf], [0.])
            add(center - extent - margin - low + S[k], [0.], [ca.inf])
            du = uk - (Pu if k == 0 else U[:, k - 1])
            cost += (c.q_contour * (lateral - n_ref)**2 + c.q_lag * e_lag**2 - c.q_progress * c.dt * uk[2]
                     + c.r_steer_rate * uk[0]**2 + c.r_accel * uk[1]**2
                     + c.r_d_steer_rate * du[0]**2 + c.r_d_accel * du[1]**2
                     + c.q_slip * xn[6]**2
                     + c.slack_linear * S[k] + c.slack_quadratic * S[k]**2)
        w = ca.vertcat(ca.vec(X), ca.vec(U), S)
        params = ca.vertcat(P0, Pu, ca.vec(Pref))
        nlp = {'x': w, 'f': cost, 'g': ca.vertcat(*g), 'p': params}
        # Variable bounds: states, inputs, slack.
        big = 1e6
        lx = np.tile([-big, -big, p['s_min'], 0., -big, -big, -big, -big], N + 1)
        ux = np.tile([big, big, p['s_max'], c.v_max, big, big, big, big], N + 1)
        lu = np.tile([p['sv_min'], -p['a_max'], 0.], N)
        uu = np.tile([p['sv_max'], p['a_max'], c.progress_speed_max], N)
        self.lbw = np.r_[lx, lu, np.zeros(N)]
        self.ubw = np.r_[ux, uu, np.full(N, big)]
        self.lbg = np.concatenate([np.atleast_1d(v) for v in lbg]).astype(float)
        self.ubg = np.concatenate([np.atleast_1d(v) for v in ubg]).astype(float)
        if c.solver == 'ipopt':
            base = {'ipopt.print_level': 0, 'print_time': 0, 'ipopt.sb': 'yes',
                    'ipopt.max_iter': c.max_iter, 'ipopt.tol': 1e-4, 'ipopt.acceptable_tol': 1e-2}
            # A cold start needs the default barrier (mu_init 0.1): with a small
            # barrier IPOPT settles on the standstill local optimum. Warm starts
            # from the shifted previous solution use a small barrier.
            warm = dict(base, **{'ipopt.mu_init': 1e-3, 'ipopt.warm_start_init_point': 'yes',
                                 'ipopt.warm_start_bound_push': 1e-6,
                                 'ipopt.warm_start_mult_bound_push': 1e-6})
            cold = dict(base, **c.solver_options)
            warm.update(c.solver_options)
        else:
            cold = warm = dict({'print_time': 0}, **c.solver_options)
        source = compiled_nlp(nlp, c.solver, cold) if c.compiled else nlp
        self.cold_solver = ca.nlpsol('mpcc_cold', c.solver, source, cold)
        self.warm_solver = ca.nlpsol('mpcc_warm', c.solver, source, warm)
        self.n_w = w.shape[0]
        self.lam_g = None

    def _unpack(self, w):
        c, N = self.cfg, self.cfg.horizon
        nX = self.NX * (N + 1)
        X = np.reshape(w[:nX], (N + 1, self.NX)).T
        U = np.reshape(w[nX:nX + self.NU * N], (N, self.NU)).T
        return X, U

    def _pack(self, X, U):
        return np.r_[X.T.ravel(), U.T.ravel(), np.zeros(self.cfg.horizon)]

    def solve(self, state, s0, u_prev=None, corridor=None, fresh=False):
        """state: gym state (7,), s0: current progress. Returns (U, X, info).

        corridor: optional callable s -> (n_low, n_high) per stage; defaults to
        the track bounds of the raceline.
        fresh: the constraints changed (e.g. a new obstacle): keep the shifted
        primal guess but restart the barrier (cold solver), which copes far
        better with an initial guess that violates the new constraints.
        """
        start = time.perf_counter()
        c, N, tr = self.cfg, self.cfg.horizon, self.track
        x0 = np.r_[state, s0]
        # [1211_mpcc] the stage-0 state has hard bounds (steering limits, 0 <= v <= v_max); a
        # predicted state slightly past them (e.g. steering 0.427 > 0.419 after the actuator
        # model overshoots) made IPOPT report Infeasible_Problem_Detected for the whole solve.
        x0[2] = min(max(x0[2], self.p['s_min']), self.p['s_max'])
        x0[3] = min(max(x0[3], 0.0), c.v_max)
        if self.warm is not None:
            Xw, Uw = self.warm
            X_init = np.hstack((Xw[:, 1:], Xw[:, -1:]))
            U_init = np.hstack((Uw[:, 1:], Uw[:, -1:]))
            X_init[:, 0] = x0
            # Shift the previous progress so it starts at the new s0 (handles lap wrap).
            s_bar = X_init[vm.NX, 1:] - (Xw[vm.NX, 1] - s0)
        else:
            X_init, U_init = self._rollout_guess(x0)
            s_bar = X_init[vm.NX, 1:]
        lam = (self.lam_g, self.lam_x) if self.warm is not None and self.lam_g is not None and not fresh else None
        # The reference is linearized at s_bar. If the solution's progress ends
        # far from s_bar (cold start, strong acceleration), re-linearize at the
        # solution and solve again from it.
        for attempt in range(c.max_relinearizations + 1):
            U, X, ok, stats, lam_next = self._solve_at(x0, s_bar, X_init, U_init, u_prev, corridor, lam)
            if not ok:
                break
            mismatch = float(np.max(np.abs(X[vm.NX, 1:] - s_bar)))
            if mismatch < c.relinearize_tolerance or time.perf_counter() - start > c.relinearize_budget:
                break
            s_bar, X_init, U_init, lam = X[vm.NX, 1:].copy(), X, U, lam_next
        if (ok and c.standstill_progress > 0 and state[3] < c.standstill_speed
                and X[vm.NX, -1] - X[vm.NX, 0] < c.standstill_progress):
            X_r, U_r = self._rollout_guess(x0)
            U2, X2, ok2, stats2, lam2 = self._solve_at(x0, X_r[vm.NX, 1:], X_r, U_r, u_prev, corridor, None)
            if ok2 and X2[vm.NX, -1] - X2[vm.NX, 0] > X[vm.NX, -1] - X[vm.NX, 0]:
                U, X, stats, lam_next = U2, X2, stats2, lam2
        if ok:
            self.warm = (X, U)
            self.lam_g, self.lam_x = lam_next
        else:
            self.warm = None
            self.lam_g = None
        return U, X, {'ok': ok, 'iter': stats.get('iter_count', -1), 'status': stats.get('return_status', ''),
                      'relinearizations': attempt}

    def _rollout_guess(self, x0):
        """Cold-start guess: roll the model out with pure pursuit on the raceline
        and the raceline speed profile (capped at v_max)."""
        c, N, tr, p = self.cfg, self.cfg.horizon, self.track, self.p
        X = np.zeros((self.NX, N + 1))
        U = np.zeros((self.NU, N))
        X[:, 0] = x0
        x = np.array(x0[:vm.NX], dtype=float)
        s = float(x0[vm.NX])
        wheelbase = p['lf'] + p['lr']
        for k in range(N):
            look = max(0.6, 0.35 * x[3])
            s = s + max(0.0, np.cos(x[4] - np.interp(s, tr.s, tr.psi))) * x[3] * c.dt
            tx, ty = np.interp(s + look, tr.s, tr.x), np.interp(s + look, tr.s, tr.y)
            alpha = np.arctan2(ty - x[1], tx - x[0]) - x[4]
            alpha = np.arctan2(np.sin(alpha), np.cos(alpha))
            steer = np.clip(np.arctan2(2 * wheelbase * np.sin(alpha), look), p['s_min'], p['s_max'])
            target = min(np.interp(s, tr.s, tr.speed), c.v_max)
            sv = np.clip((steer - x[2]) / c.dt, p['sv_min'], p['sv_max'])
            accel = np.clip(4.0 * (target - x[3]), -p['a_max'], p['a_max'])
            x = np.array(self.F_guess(x, [sv, accel])).ravel()
            X[:vm.NX, k + 1] = x
            X[vm.NX, k + 1] = s
            U[:, k] = (sv, accel, x[3])
        return X, U

    def _solve_at(self, x0, s_bar, X_init, U_init, u_prev, corridor, lam):
        tr = self.track
        X_init = X_init.copy()
        X_init[vm.NX] = np.r_[x0[vm.NX], s_bar]
        v_cap = None
        if corridor is None:
            d_left, d_right = tr.body_bounds(s_bar)
            low, high, n_ref = -d_right, d_left, np.zeros_like(s_bar)
        else:
            out = corridor(s_bar, X_init[3, 1:])
            low, high, n_ref = out[:3]
            if len(out) > 3:
                v_cap = out[3]
        ref = np.vstack((np.interp(s_bar, tr.s, tr.x), np.interp(s_bar, tr.s, tr.y),
                         np.interp(s_bar, tr.s, tr.psi), s_bar, low, high, n_ref))
        # Reference headings must be continuous with the vehicle yaw.
        offset = np.round((x0[4] - ref[2, 0]) / (2 * np.pi)) * 2 * np.pi
        ref[2] += offset
        params = np.r_[x0, np.zeros(self.NU) if u_prev is None else u_prev, ref.T.ravel()]
        ubw = self.ubw
        if v_cap is not None:
            # Per-stage speed caps (stages 1..N), never tighter than hard braking allows.
            k = np.arange(1, self.cfg.horizon + 1)
            reachable = x0[3] - SPEED_CAP_BRAKE * self.p['a_max'] * self.cfg.dt * k
            cap = np.minimum(np.maximum(v_cap, reachable), self.cfg.v_max)
            ubw = ubw.copy()
            ubw[k * (vm.NX + 1) + 3] = cap
        args = dict(x0=self._pack(X_init, U_init), p=params, lbx=self.lbw, ubx=ubw,
                    lbg=self.lbg, ubg=self.ubg)
        solver = self.cold_solver
        if lam is not None:
            args['lam_g0'], args['lam_x0'] = lam
            solver = self.warm_solver
        sol = solver(**args)
        stats = solver.stats()
        w = np.array(sol['x']).ravel()
        X, U = self._unpack(w)
        ok = np.all(np.isfinite(w)) and (stats.get('success', False)
                                         or stats.get('return_status') == 'Solved To Acceptable Level')
        lam_next = (np.array(sol['lam_g']).ravel(), np.array(sol['lam_x']).ravel())
        return U, X, bool(ok), stats, lam_next


class MPCCStagewise(MPCC):
    """Same MPCC, written stage by stage so a structure-exploiting OCP solver
    (fatrop, shipped with CasADi) can be used.

    Differences to MPCC._build needed for the stage structure:
    - the previous input is part of the state (input-rate costs stay stage-local);
    - the slack is an input of each stage;
    - the track constraint and stage cost act on x_k for k = 1..N with the
      reference of stage k; the terminal state has cost but no track constraint.
    Decision vector order: z_0, v_0, z_1, v_1, ..., z_N with
    z = [vehicle state(7), s, previous input(3)], v = [sv, accel, progress speed, slack].
    """
    NZ = MPCC.NX + MPCC.NU      # 11
    NV = MPCC.NU + 1            # 4

    def _build(self):
        c, p = self.cfg, self.p
        N, nz, nv = c.horizon, self.NZ, self.NV
        f = vm.dynamics(p, clip_inputs=False, blend_width=c.model_blend_width)
        F = vm.rk4_step(f, c.dt, c.rk4_substeps)
        self.F_guess = vm.rk4_step(vm.dynamics(p, clip_inputs=True), c.dt, c.rk4_substeps)
        Z = [ca.SX.sym(f'z{k}', nz) for k in range(N + 1)]
        V = [ca.SX.sym(f'v{k}', nv) for k in range(N)]
        P0 = ca.SX.sym('x0', self.NX)
        Pu = ca.SX.sym('u_prev', self.NU)
        Pref = ca.SX.sym('ref', 7, N)
        g, lbg, ubg = [], [], []

        def add(expr, low, high):
            g.append(expr)
            lbg.extend(np.atleast_1d(low).tolist())
            ubg.extend(np.atleast_1d(high).tolist())

        def track_terms(z, k):
            xr, yr, pr, sb, low, high, n_ref = (Pref[i, k - 1] for i in range(7))
            ds = z[vm.NX] - sb
            dx = z[0] - (xr + ca.cos(pr) * ds)
            dy = z[1] - (yr + ca.sin(pr) * ds)
            lateral = -(ca.sin(pr) * dx - ca.cos(pr) * dy)
            e_lag = -ca.cos(pr) * dx - ca.sin(pr) * dy
            heading_error = z[4] - pr
            reach = 0.5 * c.ttc_time * z[3]
            extent = (c.half_width * ca.cos(heading_error) + (c.half_length + reach) * ca.sqrt(ca.sin(heading_error)**2 + 1e-4)
                      + c.margin_speed * z[3])
            cost = c.q_contour * (lateral - n_ref)**2 + c.q_lag * e_lag**2 + c.q_slip * z[6]**2
            center = lateral + (c.footprint_offset + reach) * ca.sin(heading_error)
            return center, extent, low, high, cost

        cost = 0
        for k in range(N):
            z, v = Z[k], V[k]
            # Dynamics (gap) constraint to the next stage, then the path constraints of stage k.
            nxt = ca.vertcat(F(z[:vm.NX], v[:2]), z[vm.NX] + c.dt * v[2], v[:3])
            add(Z[k + 1] - nxt, [0.] * nz, [0.] * nz)
            if k == 0:
                add(z - ca.vertcat(P0, Pu), [0.] * nz, [0.] * nz)
            add(v[1] - vm.accel_limit(z[3], p), -ca.inf, 0.)
            if k >= 1:
                lateral, extent, low, high, track_cost = track_terms(z, k)
                add(lateral + extent + c.boundary_margin - high - v[3], -ca.inf, 0.)
                add(lateral - extent - c.boundary_margin - low + v[3], 0., ca.inf)
                cost += track_cost
            du = v[:3] - z[self.NX:]
            cost += (-c.q_progress * c.dt * v[2]
                     + c.r_steer_rate * v[0]**2 + c.r_accel * v[1]**2
                     + c.r_d_steer_rate * du[0]**2 + c.r_d_accel * du[1]**2
                     + c.slack_linear * v[3] + c.slack_quadratic * v[3]**2)
        cost += track_terms(Z[N], N)[4]
        w = ca.vertcat(*[e for k in range(N) for e in (Z[k], V[k])], Z[N])
        params = ca.vertcat(P0, Pu, ca.vec(Pref))
        nlp = {'x': w, 'f': cost, 'g': ca.vertcat(*g), 'p': params}
        big = 1e6
        lz = [-big, -big, p['s_min'], 0., -big, -big, -big, -big] + [-big] * self.NU
        uz = [big, big, p['s_max'], c.v_max, big, big, big, big] + [big] * self.NU
        lv = [p['sv_min'], -p['a_max'], 0., 0.]
        uv = [p['sv_max'], p['a_max'], c.progress_speed_max, big]
        self.lbw = np.r_[np.tile(lz + lv, N), lz].astype(float)
        self.ubw = np.r_[np.tile(uz + uv, N), uz].astype(float)
        self.lbg, self.ubg = np.array(lbg, float), np.array(ubg, float)
        if c.solver == 'fatrop':
            opts = {'print_time': 0, 'structure_detection': 'auto', 'debug': False,
                    'equality': [bool(lo == hi) for lo, hi in zip(lbg, ubg)],
                    'fatrop.print_level': 0, 'fatrop.max_iter': 100, 'fatrop.tol': 1e-4}
            opts.update(c.solver_options)
            cold = warm = opts
        else:
            base = {'ipopt.print_level': 0, 'print_time': 0, 'ipopt.sb': 'yes',
                    'ipopt.max_iter': c.max_iter, 'ipopt.tol': 1e-4, 'ipopt.acceptable_tol': 1e-2}
            warm = dict(base, **{'ipopt.mu_init': 1e-3, 'ipopt.warm_start_init_point': 'yes',
                                 'ipopt.warm_start_bound_push': 1e-6,
                                 'ipopt.warm_start_mult_bound_push': 1e-6}, **c.solver_options)
            cold = dict(base, **c.solver_options)
        source = compiled_nlp(nlp, c.solver, cold) if c.compiled else nlp
        self.cold_solver = ca.nlpsol('mpcc_cold', c.solver, source, cold)
        self.warm_solver = ca.nlpsol('mpcc_warm', c.solver, source, warm) if warm is not cold else self.cold_solver
        self.lam_g = None

    def _unpack(self, w):
        N, nz, nv = self.cfg.horizon, self.NZ, self.NV
        body = np.reshape(w[:N * (nz + nv)], (N, nz + nv))
        X = np.vstack((body[:, :self.NX], w[N * (nz + nv):N * (nz + nv) + self.NX]))
        U = body[:, nz:nz + self.NU]
        return X.T, U.T

    def _pack(self, X, U):
        N = self.cfg.horizon
        prev = np.hstack((U[:, :1], U))       # previous input per stage (approximate guess)
        rows = [np.r_[X[:, k], prev[:, k], U[:, k], 0.0] for k in range(N)]
        return np.r_[np.concatenate(rows), X[:, N], prev[:, N]]
