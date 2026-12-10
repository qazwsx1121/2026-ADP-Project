"""Gymnasium transport through the installed ROS simulator and Race Manager."""
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
import gymnasium as gym
from gymnasium import spaces
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Int32, String

from sensors import MAP, ROOT, Raceline, Sensors, stamp_ns


def append_csv(path, row):
    exists = path.exists()
    with path.open("a", newline="") as handle:
        writer = csv.DictWriter(handle, row.keys())
        if not exists:
            writer.writeheader()
        writer.writerow(row)


class ManagedProcess:
    def __init__(self, argv, log, quiet_stdout=False):
        env = os.environ.copy()
        env["ROS_LOG_DIR"] = str(log.parent / "ros")
        env["PYTHONPATH"] = os.pathsep.join(
            path for path in env.get("PYTHONPATH", "").split(os.pathsep)
            if Path(path).name not in ("berlin-rl-deps", "berlin-rl-cuda")
        )
        with log.open("w") as handle:
            self.process = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.DEVNULL if quiet_stdout else handle,
                                            stderr=handle if quiet_stdout else subprocess.STDOUT, env=env,
                                            start_new_session=True)

    def check(self):
        if self.process.poll() is not None:
            raise RuntimeError(f"Process exited {self.process.returncode}: {self.process.args}")

    def close(self):
        if self.process.poll() is not None:
            return
        for sig, timeout in ((signal.SIGINT, 7), (signal.SIGTERM, 4), (signal.SIGKILL, 3)):
            try:
                os.killpg(self.process.pid, sig)
                self.process.wait(timeout=timeout)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue


class BerlinEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, cfg, directory):
        self.cfg = cfg
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.node = self.make_sensors(cfg)
        self.action_space = spaces.Box(-1., 1., shape=(2,), dtype=np.float32)
        self.observation_space = self.node.space
        self.manager = self.manager_temp = self.sim = None
        self.center = Raceline("centerline_waypoints")
        self.start_points = self.center.points[:-1]
        # Use the existing deterministic simulator start procedure for scoring runs.
        points = json.loads((MAP / "global_waypoints.json").read_text())["centerline_waypoints"]["wpnts"]
        start = min(points, key=lambda point: abs(point["s_m"] - (points[-1]["s_m"] - .8)))
        self.start = tuple(start[key] for key in ("x_m", "y_m", "psi_rad"))
        self.stage = 0
        self.completed_episodes = 0
        self.difficulty = 1.
        self.override = None
        self.collision = "none"
        self.collision_seen = "none"
        self.laps = self.placed = 0
        self.layout_at = self.collision_at = 0.
        self.layout = ()
        self.passed = set()
        self.node.create_subscription(Odometry, "/car_state/odom_GT",
                                      lambda msg: self.node.receive("gt", msg), qos_profile_sensor_data)
        self.node.create_subscription(String, "/sim/collision", self.on_collision, 10)
        self.node.create_subscription(Int32, "/sim/lap_count", self.on_lap, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PoseArray, "/sim/obstacles", self.on_layout, latched)
        self.reset_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.sim = ManagedProcess(["ros2", "launch", str(ROOT / "berlin_rl/headless.launch.py")],
                                  self.directory / "sim.log")

    def make_sensors(self, cfg):
        return Sensors(cfg)

    def on_lap(self, msg):
        self.laps = max(self.laps, msg.data)

    def on_collision(self, msg):
        self.collision = msg.data
        self.collision_at = time.monotonic()
        if msg.data in ("wall", "obstacle"):
            self.collision_seen = msg.data

    def on_layout(self, msg):
        self.layout_at = stamp_ns(msg)
        self.placed = len(msg.poses)
        self.layout = tuple(
            (round(p.position.x, 4), round(p.position.y, 4)) for p in msg.poses
        )

    def until(self, condition, seconds, label):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            self.sim.check()
            if self.manager:
                self.manager.check()
            rclpy.spin_once(self.node, timeout_sec=.015)

    def current_gt(self):
        msg = self.node.messages["gt"][2]
        p = msg.pose.pose.position
        return p.x, p.y, msg.twist.twist.linear.x

    def stage_task(self):
        if self.override is not None:
            return self.override
        levels = [0, 0, 1, 3, 5, 5]
        counts = [levels[self.stage]]
        if self.stage > 1:
            counts = [0, 1, 3, 5] if self.stage == 5 else list(dict.fromkeys(levels[:self.stage + 1]))
            if self.np_random.random() < .72 and self.stage != 5:
                counts = [levels[self.stage]]
        return dict(seed=int(self.np_random.integers(1000, 600000)), obstacles=int(self.np_random.choice(counts)),
                    limit=self.cfg["limits"][self.stage] * self.difficulty, duration=50, laps=2,
                    noise=float(self.np_random.uniform(0., 1.5)) if self.stage == 5 else 0.,
                    random_start=self.stage == 0 and self.np_random.random() < .45)

    def drive_ready(self):
        return self.node.drive.get_subscription_count() >= 1

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.until(lambda: "gt" in self.node.messages and self.node.count_publishers("/drive") == 1
                   and self.drive_ready() and self.node.ready() and
                   {"bridge", "particle_filter"} <= {
                       endpoint.node_name for endpoint in self.node.get_subscriptions_info_by_topic("/initialpose")
                   },
                   50, "simulator/actor discovery")
        self.node.send(0., 0.)
        if self.manager is not None:
            self.manager.close()
            self.manager = None
            self.manager_temp.cleanup()
        self.node.history.clear()
        self.task = self.stage_task()
        self.laps = 0
        self.layout_at = 0
        self.layout = ()
        self.passed.clear()
        point = self.start
        if self.task.get("random_start"):
            index = int(self.np_random.integers(len(self.start_points)))
            x, y = self.start_points[index, :2]
            dx, dy = self.center.vectors[index]
            point = (float(x), float(y), math.atan2(dy, dx))
        reset = PoseWithCovarianceStamped()
        reset.header.stamp = self.node.get_clock().now().to_msg()
        reset.header.frame_id = "map"
        reset.pose.pose.position.x, reset.pose.pose.position.y = point[:2]
        reset.pose.pose.orientation.z, reset.pose.pose.orientation.w = math.sin(point[2]/2), math.cos(point[2]/2)
        reset.pose.covariance[0] = reset.pose.covariance[7] = .015
        reset.pose.covariance[35] = .025
        def localized():
            if not self.node.ready(boundary):
                return False
            pose = self.node.messages["pf"][2].pose.pose.position
            return math.dist((pose.x, pose.y), point[:2]) < .8

        for attempt in range(3):
            reset.header.stamp = self.node.get_clock().now().to_msg()
            boundary = stamp_ns(reset)
            self.reset_pub.publish(reset)
            self.reset_pub.wait_for_all_acked(Duration(seconds=1.))
            try:
                self.until(lambda: self.node.messages["gt"][0] > boundary and
                           math.dist(self.current_gt()[:2], point[:2]) < .20 and abs(self.current_gt()[2]) < .15
                           and self.collision == "none" and localized(), 5., "GT/PF reset barrier")
                break
            except TimeoutError:
                if attempt == 2:
                    raise
        self.manager_temp = tempfile.TemporaryDirectory(prefix="race-", dir=self.directory)
        race = Path(self.manager_temp.name)
        manager_at = self.node.get_clock().now().nanoseconds
        self.manager = ManagedProcess(
            ["ros2", "launch", "race_manager", "race_manager_launch.xml", "map_name:=berlin",
             f"seed:={self.task['seed']}", f"num_obstacles:={self.task['obstacles']}",
             f"log_dir:={race}", "plot:=false"], race / "manager.log",
        )
        self.until(lambda: self.layout_at > manager_at and localized()
                   and any(race.glob("race_result*.json")), 25, "Race Manager placement or fresh sensors")
        self.collision_seen = "none"
        self.initial = self.last = time.monotonic()
        self.progress = self.high = 0.
        self.progress_at = self.initial
        self.progress_anchor = 0.
        self.gt_position = self.current_gt()[:2]
        self.gt_stamp = self.node.messages["gt"][0]
        self.station = self.center.project(*self.gt_position)
        self.prev_steering = 0.
        self.prev_delta = 0.
        self.reward_sum = self.speed_sum = self.latency_sum = 0.
        self.steps = self.reversals = self.clean_laps = 0
        self.race = race
        return self.node.observation(self.np_random, self.task["noise"]), {}

    def action_applied(self, published):
        return True

    def step(self, action):
        start = time.monotonic()
        published = self.node.action(action, self.task["limit"])
        target = published + int(self.cfg["control_period"] * 1e9)
        self.until(lambda: self.node.messages["gt"][0] >= target and
                   self.node.ready(published) and self.node.messages["scan"][0] >= target
                   and self.action_applied(published),
                   self.cfg["sensor_timeout"], "No fresh observation after action")
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        obs = self.node.observation(self.np_random, self.task["noise"])
        x, y, speed = self.current_gt()
        stamp = self.node.messages["gt"][0]
        travel = math.dist((x, y), self.gt_position)
        gt_dt = (stamp - self.gt_stamp) * 1e-9
        if not math.isfinite(travel) or gt_dt <= 0 or travel > max(.5, 20. * gt_dt + .2):
            raise RuntimeError(f"Invalid GT motion: travel={travel:.3f} m, dt={gt_dt:.3f} s")
        old_station = self.station
        stationary = self.cfg.get("residual") and travel < .002
        station = old_station if stationary else self.center.project_near(x, y, old_station, travel)
        progress = self.center.delta(old_station, station)
        self.gt_position, self.gt_stamp = (x, y), stamp
        self.station = station
        self.progress += progress
        forward = max(0., self.progress - self.high)
        self.high = max(self.progress, self.high)
        if self.high - self.progress_anchor >= .12:
            self.progress_at = now
            self.progress_anchor = self.high
        steering = self.node.command[0]
        delta = steering - self.prev_steering
        self.reversals += int(abs(delta) > .035 and abs(self.prev_delta) > .035 and delta * self.prev_delta < 0)
        self.prev_steering, self.prev_delta = steering, delta
        self.steps += 1
        self.speed_sum += speed
        self.latency_sum += now - start
        collision = self.collision_seen != "none"
        stalled = now - self.progress_at >= 5.
        wrong_way = self.progress < -1.5 or self.progress < self.high - 2.5
        ended = collision or stalled or wrong_way
        timeout = now - self.initial >= self.task["duration"]
        new_laps = max(0, self.laps - self.clean_laps)
        reward = self.reward_terms(obs, speed, progress, forward, dt, gt_dt, delta,
                                   collision, stalled or wrong_way, new_laps, old_station, ended)
        truncated = (timeout or self.laps >= self.task["laps"]) and not ended
        self.reward_sum += reward
        info = {}
        if ended or truncated:
            self.node.send(0., 0.)
            race = self.result()
            times = [lap["time"] for lap in race["laps"] if not lap["partial"] and not lap["total"]]
            info["race"] = dict(seed=self.task["seed"], obstacles=self.task["obstacles"], stage=self.stage,
                                steps=self.steps, seconds=now-self.initial, reward=self.reward_sum,
                                laps=len(times), best=min(times) if times else None,
                                average=float(np.mean(times)) if times else None,
                                collision=int(collision), collision_kind=self.collision_seen,
                                stalled=int(stalled), progress=self.high,
                                speed=self.speed_sum/self.steps, steering_reversals=self.reversals,
                                step_latency_ms=1000*self.latency_sum/self.steps)
            self.augment_episode(info["race"])
            self.completed_episodes += 1
            append_csv(self.directory / ("evaluation.csv" if self.override else "training.csv"), info["race"])
        return obs, float(reward), ended, truncated, info

    def augment_episode(self, race):
        pass

    def reward_terms(self, obs, speed, progress, forward, dt, gt_dt, delta,
                     collision, failed, new_laps, old_station, ended):
        r = self.cfg["reward"]
        frontal = obs["scan"][-1, self.cfg["scan_beams"]//2 - 5:self.cfg["scan_beams"]//2 + 5]
        danger = max(0., (.35 + .16 * speed) - float(frontal.min()) * 12)
        reward = (r["progress"] * forward - r["backward"] * max(0., -progress)
                  - r["time"] * dt - r["steering"] * delta**2 - r["danger"] * danger * dt)
        if not ended and forward > 0. and progress > 0.:
            for obstacle in self.layout:
                key = (self.laps, obstacle)
                if key in self.passed:
                    continue
                after = (self.center.project(*obstacle) + .7) % self.center.length
                if 0. < self.center.delta(old_station, after) <= progress:
                    self.passed.add(key)
                    reward += r.get("pass_obstacle", .8)
        if collision:
            reward = -r["collision"]
        elif failed:
            reward -= r["stall"]
        elif new_laps:
            times = self.result()["laps"]
            latest = times[-1]["time"] if times else 180.
            reward += new_laps * (r["lap"] + r["fast_lap"] * min(1., 10 / max(latest, .01)))
            self.clean_laps = self.laps
        return reward

    def result(self):
        paths = list(self.race.glob("race_result*.json"))
        if paths:
            for _ in range(3):
                try:
                    return json.loads(paths[0].read_text())
                except json.JSONDecodeError:
                    time.sleep(.005)
        return {"laps": []}

    def close(self):
        if self.node.count_publishers("/drive") == 1:
            try:
                self.node.send(0., 0.)
            except RuntimeError:
                pass
        if self.manager:
            self.manager.close()
            self.manager_temp.cleanup()
        if self.sim:
            self.sim.close()
        self.node.destroy_node()
