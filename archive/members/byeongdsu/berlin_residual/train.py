"""Speed-only residual SAC around the archived PF/CUDA MPPI + PP stack."""
import json
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "berlin_rl"))

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import TwistStamped
import gymnasium as gym
import numpy as np
import rclpy
from std_msgs.msg import Float32MultiArray

import learner
from driver_patch import generate
from environment import BerlinEnv, ManagedProcess, append_csv
from sensors import MAP, Sensors, stamp_ns


class ResidualSensors(Sensors):
    def __init__(self, cfg):
        super().__init__(cfg, publish_drive=False)
        self.residual = self.create_publisher(TwistStamped, "/residual/action", 10)
        self.reference = (0., 0., 0.)
        self.create_subscription(AckermannDriveStamped, "/drive", self.applied, 10)
        self.create_subscription(Float32MultiArray, "/residual/reference", self.report, 5)

    def applied(self, msg):
        self.command = (msg.drive.steering_angle, msg.drive.speed)
        self.receive("applied", msg)

    def report(self, msg):
        if len(msg.data) == 3:
            self.reference = tuple(msg.data)

    def send(self, steering, speed):
        return self.publish_delta(0., False)

    def publish_delta(self, delta, enabled):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(delta)
        msg.twist.linear.y = float(enabled)
        self.residual.publish(msg)
        return stamp_ns(msg)

    def action(self, action, limit):
        if self.count_publishers("/drive") != 1:
            raise RuntimeError("Expected one MPPI /drive publisher")
        if not np.isfinite(action).all():
            raise ValueError("Nonfinite residual")
        return self.publish_delta(.15 * float(np.clip(action[0], -1., 1.)), True)


class ResidualEnv(BerlinEnv):
    def __init__(self, cfg, directory):
        super().__init__(cfg, directory)
        self.action_space = gym.spaces.Box(-1., 1., (1,), np.float32)
        archive = HERE.parents[1] / "berlin-teacher-experiments/baseline"
        driver = self.directory / "residual_driver.py"
        generate(archive / "pf.py", driver, clearance_gate=cfg.get("clearance_gate", False))
        self.raceline = ManagedProcess([
            "ros2", "run", "global_planner", "global_trajectory_publisher", "--ros-args",
            "-p", f"map_path:={MAP}"], self.directory / "raceline.log")
        self.planner = ManagedProcess([
            "python3", "-u", str(driver), "--drive", "--speed", "6.2",
            "--solver", str(archive / "libberlin_mppi_solver.so")], self.directory / "planner-current.log", quiet_stdout=not cfg.get("diagnostics", False))

    def make_sensors(self, cfg):
        return ResidualSensors(cfg)

    def drive_ready(self):
        self.planner.check()
        self.raceline.check()
        return self.node.residual.get_subscription_count() == 1

    def action_applied(self, published):
        self.planner.check()
        return self.node.messages.get("applied", (0,))[0] > published

    def stage_task(self):
        if self.override is not None:
            return self.override
        seed = int(self.np_random.integers(10000, 600000))
        return dict(seed=seed,
                    obstacles=int(self.np_random.choice((1, 3, 5))), limit=6.2,
                    duration=85, laps=3, noise=0.)

    def reset(self, **kwargs):
        if self.node.count_publishers("/drive") == 1:
            stamp = self.node.send(0., 0.)
            self.until(lambda: self.node.messages.get("applied", (0,))[0] > stamp
                       and self.node.command[1] == 0., 2., "MPPI stop before reset")
        self.terms = dict(progress=0., time=0., lap=0., collision=0., stuck=0., steering=0., clearance=0.)
        self.discounted = 0.
        self.request_sum = self.applied_sum = self.clipped = self.base_sum = self.final_sum = 0.
        return super().reset(**kwargs)

    def reward_terms(self, obs, speed, progress, forward, dt, gt_dt, delta,
                     collision, failed, new_laps, old_station, ended):
        r = self.cfg["reward"]
        valid = [lap for lap in self.result()["laps"] if not lap["partial"] and not lap["total"]] if new_laps else []
        earned = max(0, len(valid) - self.clean_laps) if not ended else 0
        self.clean_laps += earned
        if abs(progress) < .002:
            progress = 0.
        values = dict(progress=r["progress"]*progress, time=-r["time"]*gt_dt,
                      lap=r["lap"]*earned, collision=-r["collision"]*collision,
                      stuck=-r["stall"]*bool(failed and not collision),
                      steering=-r["steering"]*(delta/.1)**2,
                      clearance=-r["danger"]*max(0., .25-float(obs["scan"][-1].min())*12)*gt_dt)
        for key, value in values.items():
            self.terms[key] += value
        value = sum(values.values())
        self.discounted += .99**(self.steps-1)*value
        base, requested, permitted = self.node.reference
        self.base_sum += base
        self.request_sum += requested
        self.applied_sum += permitted
        self.final_sum += self.node.command[1]
        self.clipped += int(abs(requested-permitted) > .002)
        if self.steps % 10 == 0:
            path = self.directory / "controls.csv"
            if path.exists() and path.stat().st_size > 2_000_000:
                path.replace(self.directory / "controls.previous.csv")
            append_csv(path, dict(timestamp_ns=self.gt_stamp, seed=self.task["seed"], step=self.steps,
                                  base_reference=base, delta_requested=requested,
                                  delta_in_reference=permitted, actual_speed_command=self.node.command[1],
                                  actual_steering_command=self.node.command[0]))
        return value

    def augment_episode(self, row):
        row.update({f"reward_{key}": value for key,value in self.terms.items()})
        row.update(discounted_reward=self.discounted, base_speed=self.base_sum/self.steps,
                   requested_delta=self.request_sum/self.steps, applied_ref_delta=self.applied_sum/self.steps,
                   clipped_fraction=self.clipped/self.steps, final_speed_command=self.final_sum/self.steps)

    def close(self):
        for child in (getattr(self,"planner",None),getattr(self,"raceline",None)):
            if child is not None:
                child.close()
        super().close()


def baseline(directory, config, counts):
    rclpy.init()
    env = ResidualEnv(config, directory)
    try:
        for count in counts:
            env.override = dict(seed=751701, obstacles=count, limit=6.2, duration=85, laps=2, noise=0.)
            env.reset(seed=config["seed"])
            for _ in range(900):
                _, _, ended, truncated, info = env.step(np.zeros(1, dtype=np.float32))
                if ended or truncated:
                    append_csv(Path(directory)/"baseline.csv", info["race"])
                    print(json.dumps(info["race"]), flush=True)
                    break
    finally:
        env.close()
        rclpy.try_shutdown()


class ZeroResidual:
    def __init__(self, model):
        self.num_timesteps = model.num_timesteps

    def predict(self, obs, deterministic=True):
        return np.zeros(1, dtype=np.float32), None


def validate(model, env, directory, cfg, state, stop):
    reference = (env, [5], [2047], 6.2, 10, 180)
    zero_reference = learner.evaluate(ZeroResidual(model), *reference, stop=stop)
    learned_reference = learner.evaluate(model, *reference, stop=stop)
    if stop():
        return
    for label, rows in (("zero-2047", zero_reference), ("residual-2047", learned_reference)):
        for row in rows:
            append_csv(directory/"validation.csv", dict(phase=label, **row))
    settings = (env, [1, 3, 5], cfg["validation_seeds"], 6.2, 3, 120)
    zero = learner.evaluate(ZeroResidual(model), *settings, stop=stop)
    learned = learner.evaluate(model, *settings, stop=stop)
    if stop():
        return
    for label, rows in (("zero", zero), ("residual", learned)):
        for row in rows:
            append_csv(directory/"validation.csv", dict(phase=label, **row))
    score = learner.evaluation_score(learned)
    benchmark = learner.evaluation_score(zero)
    preserves_safety = all(
        b["laps"] >= a["laps"] and b["collision"] <= a["collision"] and b["stalled"] <= a["stalled"]
        for a, b in zip(zero, learned)
    )
    race = learned_reference[0]
    passes_reference = race["laps"] == 10 and not race["collision"] and not race["stalled"]
    beats_reference = race["best"] is not None and race["best"] < 16.49
    if passes_reference and beats_reference and preserves_safety and score > benchmark and (state.get("best_score") is None or score > state["best_score"]):
        state["best_score"] = score
        model.save(directory/"best-residual.tmp.zip")
        (directory/"best-residual.tmp.zip").replace(directory/"best-residual.zip")
        learner.export_actor(model, directory/"best-residual-actor", cfg, 6.2)
    state["evaluation_elapsed"] = 0.


original_make_model = learner.make_model


def make_model(*args, **kwargs):
    model = original_make_model(*args, **kwargs)
    model.actor.mu.weight.data.zero_()
    model.actor.mu.bias.data.zero_()
    model.actor.log_std.weight.data.zero_()
    model.actor.log_std.bias.data.fill_(-2.5)
    return model


if __name__ == "__main__":
    config_path = HERE / "config.json"
    config = json.loads(config_path.read_text())
    if len(sys.argv) > 1 and sys.argv[1] == "baseline":
        baseline(Path(sys.argv[2]).resolve(), config, [int(x) for x in sys.argv[3:]])
    else:
        os.environ["BERLIN_RL_CONFIG"] = str(config_path)
        learner.BerlinEnv = ResidualEnv
        learner.validate = validate
        learner.make_model = make_model
        learner.main()
