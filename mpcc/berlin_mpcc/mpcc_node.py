"""ROS 2 node: MPCC racing controller for the Berlin simulator (no ground truth).

Inputs : /pf/pose/odom (particle filter pose), /vesc/sensors/imu/raw (yaw rate),
         the Berlin raceline file (map data, not ground truth).
Output : /drive (AckermannDriveStamped).

Structure
- A solver thread runs the MPCC at 20 Hz (CasADi releases the GIL).
- A 100 Hz timer turns the latest plan into /drive commands. The gym applies a
  P speed controller and a bang-bang steering actuator to every command, so the
  node keeps its own copy of those actuators to know the current speed and
  steering angle, and commands v_cmd = v + a / kp to realize the planned
  acceleration a.
- The PF pose is propagated from its stamp to the time the plan will be applied.

The command line accepts the run_trial.py interface (--solver, --drive, --speed);
--speed sets the MPCC top speed and --solver is ignored.
"""
import os

# One thread for the linear algebra: the solver must not starve the particle
# filter and simulator of CPU.
for _var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_var, '1')

import argparse  # noqa: E402
import math  # noqa: E402
import queue  # noqa: E402
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))
import vehicle_model as vm  # noqa: E402
from mpcc import MPCC, MpccConfig, Track  # noqa: E402
from obstacles import ObstacleField  # noqa: E402
import obstacles as obstacles_mod  # noqa: E402
from scan_refine import ScanRefiner  # noqa: E402

ROOT = vm.stack_root()
COMMAND_PERIOD = 0.01
STEER_DELAY = 0.02          # gym steer_buffer_size = 2 at 0.01 s
PLAN_TIMEOUT = 0.30         # reuse a plan at most this long after a failed solve
SENSOR_TIMEOUT = 0.30
LEAD_MIN, LEAD_MAX = 0.02, 0.08   # bounds of the latency prediction
LAG_CANDIDATES = np.arange(0.0, 0.081, 0.01)
LAG_MIN_SPEED = 2.0         # latency is unobservable when slow
STOP_DURATION = 2.0         # braking time after a stop request before exiting
REFINE_TIMEOUT = 0.15       # fall back to the PF pose if no refined pose for this long
REFINE_MAX_RESIDUAL = 0.05  # median |distance to wall| of inlier scan points [m]


LOG_QUEUE = queue.SimpleQueue()


def _log_writer():
    # [1211_mpcc] stdout is written by this thread only. Before, every control thread wrote and
    # flushed stdout itself under one lock; when the write blocked (disk writeback), the solver,
    # scan and command callbacks all stopped for seconds (gaps of 1-25 s in ROS drive logs) while
    # the car kept its last command and drove into a wall.
    while True:
        lines = [LOG_QUEUE.get()]
        while not LOG_QUEUE.empty() and len(lines) < 1000:
            lines.append(LOG_QUEUE.get())
        sys.stdout.write(''.join(lines))
        sys.stdout.flush()


threading.Thread(target=_log_writer, daemon=True).start()


def log(*fields):
    """One whole line per call; never blocks the caller (see _log_writer)."""
    LOG_QUEUE.put(' '.join(str(f) for f in fields) + '\n')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class MpccNode(Node):
    def __init__(self, top_speed, drive):
        super().__init__('berlin_mpcc')
        self.p = vm.load_params()
        self.cfg = MpccConfig(v_max=top_speed)
        # [1211_mpcc] experiment overrides: BMPCC_CFG_<field>=value (development only, logged at start)
        for k, v in os.environ.items():
            if k.startswith('BMPCC_CFG_') and isinstance(getattr(self.cfg, k[10:], None), (int, float)):
                setattr(self.cfg, k[10:], type(getattr(self.cfg, k[10:]))(float(v)))
                print(f'[mpcc] override {k[10:]} = {getattr(self.cfg, k[10:])}', flush=True)
        self.track = Track(ROOT / 'stack_master/maps/berlin/global_waypoints.json')
        self.mpcc = MPCC(self.track, self.p, self.cfg)
        self.F_fine = vm.rk4_step(vm.dynamics(self.p, clip_inputs=True), 0.01)
        self.solve_times = []
        self.first_solve = None  # [1211_mpcc] start ramp reference time
        self.field = ObstacleField(self.track, ROOT / 'stack_master/maps/berlin/berlin.yaml',
                                   self.cfg.half_width, self.cfg.half_length,
                                   self.cfg.footprint_offset, self.cfg.boundary_margin,
                                   self.cfg.margin_speed)
        self.field_lock = threading.Lock()
        self.refiner = ScanRefiner(self.field.wall_distance > 0, self.field.resolution, self.field.origin)
        self.kp_accel = 10.0 * self.p['a_max'] / self.p['v_max']
        self.kp_brake = 10.0 * self.p['a_max'] / (-self.p['v_min'])
        self.lock = threading.Lock()
        self.pose = None            # (x, y, yaw, monotonic time the pose was valid)
        self.pose_age = 0.0
        self.scan_time = -math.inf
        self.pf_lag = 0.0
        self.pf_pose = None
        self.refined_time = -math.inf
        self.refine_ok = self.refine_fail = 0
        self.lag_score = None
        self.lag_samples = 0
        self.yaw_rate = 0.0
        self.imu_time = -math.inf
        # Copies of the gym actuators, advanced in the 100 Hz loop.
        self.speed = 0.0
        self.steer = 0.0
        self.steer_queue = []       # (apply time, command) for the steering delay
        self.speed_cmd = 0.0
        self.steer_cmd = 0.0
        self.plan = None            # (wall time, X, U)
        self.s = None
        self.obstacle_signature = ()
        self.u_prev = np.zeros(3)
        self.fail_streak = 0
        self.drive = drive
        self.publisher = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.create_subscription(Odometry, '/pf/pose/odom', self.on_pose, 1)
        # Topic names can be redirected for noise-robustness tests (defaults: the real sensors).
        self.create_subscription(Imu, os.environ.get('BERLIN_IMU_TOPIC', '/vesc/sensors/imu/raw'),
                                 self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, os.environ.get('BERLIN_SCAN_TOPIC', '/scan'),
                                 self.on_scan, qos_profile_sensor_data)
        self.create_timer(COMMAND_PERIOD, self.on_command_timer)
        self.running = True
        self.braking = False
        self.solver_thread = threading.Thread(target=self.solver_loop, daemon=True)
        self.solver_thread.start()
        log("LIMITS", top_speed, "MPCC")

    # ---------------------------------------------------------------- inputs
    def on_pose(self, msg):
        pose = msg.pose.pose
        # Age of the estimate (scan time to now), so the pose is propagated
        # from when it was valid, not from when it arrived.
        # The PF stamps its output at publish time, so the age is taken from the
        # arrival of the scan it was computed from (the latest scan before it).
        now = time.monotonic()
        age = now - self.scan_time if now - self.scan_time < 0.1 else 0.0
        self.pose_age = age
        age = min(max(age, 0.0), 0.2)
        pf = (pose.position.x, pose.position.y, yaw_of(pose.orientation), now - age)
        with self.lock:
            self.pf_pose = pf
            # The PF is the fallback anchor when scan refinement is not available.
            if self.pose is None or now - self.refined_time > REFINE_TIMEOUT:
                self.pose = (pf[0], pf[1], pf[2], pf[3] - self.pf_lag)

    def on_scan(self, msg):
        self.scan_time = time.monotonic()
        if self.pose is None:
            return
        if self.speed > LAG_MIN_SPEED and self.pf_pose is not None:
            # Calibrate the PF latency without ground truth: the scan is
            # current, so the right latency makes it line up with mapped walls.
            errors = np.array([
                self.field.alignment_error(msg.ranges, msg.angle_min, msg.angle_increment,
                                           self.estimate(0.0, anchor=self.pf_pose[:3] + (self.pf_pose[3] - lag,))[[0, 1, 4]])
                for lag in LAG_CANDIDATES])
            if np.all(np.isfinite(errors)):
                self.lag_score = errors if self.lag_score is None else 0.97 * self.lag_score + 0.03 * errors
                self.lag_samples += 1
                if self.lag_samples >= 10:
                    self.pf_lag = float(LAG_CANDIDATES[int(np.argmin(self.lag_score))])
        # Refine the current estimate against the map with this scan.
        state = self.estimate(0.0)
        prior = state[[0, 1, 4]]
        refined, info = self.refiner.refine(msg.ranges, msg.angle_min, msg.angle_increment, prior)
        # Accept the refined pose on its own alignment quality: the PF can lag
        # or diverge at speed, so it must not veto a good scan match.
        good = refined is not None and info.get('residual', 1.0) < REFINE_MAX_RESIDUAL
        if good:
            with self.lock:
                self.pose = (refined[0], refined[1], refined[2], self.scan_time)
            self.refined_time = self.scan_time
            self.refine_ok += 1
            pose = refined
            log("RPOSE", self.scan_time, *refined, info['residual'], info['inliers'])
        else:
            self.refine_fail += 1
            pose = prior
        with self.field_lock:
            self.field.update(msg.ranges, msg.angle_min, msg.angle_increment, tuple(pose), self.scan_time)

    def on_imu(self, msg):
        if math.isfinite(msg.angular_velocity.z):
            self.yaw_rate = msg.angular_velocity.z
            self.imu_time = time.monotonic()

    # ------------------------------------------------------------ estimation
    def estimate(self, lead, anchor=None):
        """Vehicle state `lead` seconds from now, from the PF pose and actuator copies.

        anchor: (x, y, yaw, monotonic time it is valid); defaults to the
        current anchor (refined scan pose, or the PF pose as fallback)."""
        with self.lock:
            x, y, yaw, stamp = self.pose if anchor is None else anchor
            speed, steer, rate = self.speed, self.steer, self.yaw_rate
            plan = self.plan
        beta = 0.0
        if plan is not None:
            t_plan, X, _ = plan
            k = (time.monotonic() - t_plan) / self.cfg.dt
            beta = float(np.interp(k, np.arange(X.shape[1]), X[6]))
        # Propagate the PF pose over its age plus the lead time (constant speed and yaw rate).
        age = max(0.0, time.monotonic() - stamp + lead)
        steps = max(1, int(age / 0.01))
        h = age / steps
        for _ in range(steps):
            x += h * speed * math.cos(yaw + beta)
            y += h * speed * math.sin(yaw + beta)
            yaw += h * rate
        return np.array([x, y, steer, speed, yaw, rate, beta])

    def predict(self, state, lead):
        """Roll the vehicle model forward over `lead` seconds with the inputs of the current plan."""
        with self.lock:
            plan = self.plan
        if plan is None or lead <= 0:
            return state
        t_plan, _, U = plan
        now = time.monotonic()
        x = np.asarray(state, dtype=float)
        steps = int(round(lead / 0.01))
        for i in range(steps):
            k = min(max(int((now + i * 0.01 - t_plan) / self.cfg.dt), 0), U.shape[1] - 1)
            x = np.array(self.F_fine(x, U[:2, k])).ravel()
        return x

    # ---------------------------------------------------------------- solver
    def solver_loop(self):
        period = self.cfg.dt
        next_time = time.monotonic()
        while self.running:
            next_time += period
            if self.pose is not None and time.monotonic() - self.pose[3] < SENSOR_TIMEOUT:
                self.solve_once()
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.monotonic()

    def solve_once(self):
        # The plan takes effect after the solve: start it from the state
        # predicted that far ahead by running the current plan's inputs.
        recent = self.solve_times[-10:]
        lead = min(max(float(np.median(recent)) + 0.005 if recent else 0.03, LEAD_MIN), LEAD_MAX)
        state = self.predict(self.estimate(0.0), lead)
        self.s = self.track.project(state[0], state[1], self.s)
        _, car_n = self.field.to_path(state[None, :2])
        with self.field_lock:
            if self.first_solve is None and obstacles_mod.START_MERGE > 0:
                # [1211_mpcc] rejoin the raceline gradually from the start pose (see obstacles_mod.START_MERGE)
                self.field.merge = (self.s, float(car_n[0]), obstacles_mod.START_MERGE)
            corridor = self.field.corridor_function(self.s, float(car_n[0]), float(state[3]))
            if self.first_solve is None:
                self.first_solve = time.monotonic()
            ramp_t = time.monotonic() - self.first_solve
            if ramp_t < self.cfg.start_ramp_time:
                # [1211_mpcc] start ramp (see MpccConfig.start_ramp_time)
                base = corridor
                cap = self.cfg.start_speed + self.cfg.start_accel * ramp_t

                def corridor(s_bar, speeds=None, _base=base, _cap=cap):
                    low, high, n_ref, v_cap = _base(s_bar, speeds)
                    return low, high, n_ref, np.minimum(v_cap, _cap)
            signature = self.field.signature()
            obstacles = [(round(float(o.center[0]), 2), round(float(o.center[1]), 2), round(o.s_min, 2),
                          round(o.n_min, 2), round(o.n_max, 2), o.side)
                         for o in self.field.obstacles if o.confirmed]
        start = time.monotonic()
        fresh = signature != self.obstacle_signature
        self.obstacle_signature = signature
        U, X, info = self.mpcc.solve(state, self.s, self.u_prev, corridor, fresh=fresh)
        solve_time = time.monotonic() - start
        self.solve_times.append(solve_time)
        del self.solve_times[:-50]
        ok = info['ok'] and np.all(np.isfinite(U)) and np.all(np.isfinite(X))
        if ok:
            with self.lock:
                self.plan = (start + lead, X, U)
            self.u_prev = U[:, 0]
            self.fail_streak = 0
        else:
            self.fail_streak += 1
        # run_trial.py and summarize_run.py read PLAN lines (10 fields).
        log("PLAN", time.monotonic(), *state[[0, 1, 4, 3]], solve_time,
            0.0 if ok else -1.0, float(X[vm.NX, -1] - X[vm.NX, 0]) if ok else -1.0, self.s)
        log("AGE", time.monotonic(), self.pose_age, self.pf_lag, self.refine_ok, self.refine_fail)
        if obstacles:
            log("OBS", time.monotonic(), obstacles)
        if not ok:
            log("SOLVER_FAIL", time.monotonic(), info['status'], self.fail_streak)

    # --------------------------------------------------------------- command
    def on_command_timer(self):
        now = time.monotonic()
        with self.lock:
            plan = self.plan
        steer_cmd, speed_cmd = self.steer_cmd, 0.0
        if self.braking:
            # Shutdown: keep steering along the last plan and brake to a stop,
            # so the car does not slide into a wall with the wheels straight.
            if plan is not None:
                k = min((now - plan[0]) / self.cfg.dt, plan[1].shape[1] - 1)
                steer_cmd = float(np.interp(k, np.arange(plan[1].shape[1]), plan[1][2]))
            speed_cmd = 0.0
        elif plan is not None and now - plan[0] < PLAN_TIMEOUT + self.cfg.dt:
            t_plan, X, U = plan
            k = max(0.0, (now - t_plan) / self.cfg.dt)
            # Steering reaches the actuator STEER_DELAY later, so command the
            # planned angle for that time.
            steer_cmd = float(np.interp(k + (STEER_DELAY + COMMAND_PERIOD) / self.cfg.dt,
                                        np.arange(X.shape[1]), X[2]))
            accel = float(U[1, min(int(k), U.shape[1] - 1)])
            kp = self.kp_accel if accel > 0 else self.kp_brake
            speed_cmd = max(0.0, self.speed + accel / kp)
        elif self.pose is not None:
            # No valid plan: brake moderately in a straight line.
            speed_cmd = max(0.0, self.speed - 4.0 * COMMAND_PERIOD)
        self.steer_cmd, self.speed_cmd = steer_cmd, speed_cmd
        self.advance_actuators(now, steer_cmd, speed_cmd)
        if self.drive:
            cmd = AckermannDriveStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.drive.steering_angle = steer_cmd
            cmd.drive.speed = speed_cmd
            self.publisher.publish(cmd)
        log("CMD", now, speed_cmd, steer_cmd)

    def advance_actuators(self, now, steer_cmd, speed_cmd):
        """Copy of the gym pid + actuator limits over one command period."""
        p = self.p
        self.steer_queue.append((now + STEER_DELAY, steer_cmd))
        target = self.steer
        while self.steer_queue and self.steer_queue[0][0] <= now:
            target = self.steer_queue.pop(0)[1]
        for _ in range(int(round(COMMAND_PERIOD / 0.01))):
            accel, sv = vm.gym_pid(speed_cmd, target, self.speed, self.steer, p)
            upper = p['a_max'] * p['v_switch'] / self.speed if self.speed > p['v_switch'] else p['a_max']
            accel = min(max(accel, -p['a_max']), upper)
            with self.lock:
                self.speed = max(0.0, self.speed + 0.01 * accel)
                self.steer = min(max(self.steer + 0.01 * sv, p['s_min']), p['s_max'])

    def stop(self):
        self.running = False
        time.sleep(0.05)  # let the log writer drain
        cmd = AckermannDriveStamped()
        if self.drive:
            self.publisher.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--solver', default=None, help='ignored (run_trial.py compatibility)')
    parser.add_argument('--speed', type=float, default=5.0, help='MPCC top speed [m/s]')
    parser.add_argument('--drive', action='store_true')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MpccNode(args.speed, args.drive)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.1)
        node.braking = True
        end = time.monotonic() + STOP_DURATION
        while rclpy.ok() and time.monotonic() < end and node.speed > 0.05:
            executor.spin_once(timeout_sec=.02)
    finally:
        node.stop()
        node.publisher.wait_for_all_acked(Duration(seconds=.5))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
