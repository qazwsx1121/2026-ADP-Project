"""Independent SAC training, validation and restart control."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import pickle
import random
import shutil
import signal
import time
import tempfile
import traceback

import numpy as np
import rclpy
import torch
from torch import nn
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor

from environment import BerlinEnv, append_csv


class Encoder(BaseFeaturesExtractor):
    def __init__(self, observation_space):
        super().__init__(observation_space, 96)
        channels = observation_space["scan"].shape[0]
        state_size = int(np.prod(observation_space["state"].shape))
        self.lidar = nn.Sequential(nn.Conv1d(channels, 16, 7, stride=3), nn.ReLU(),
                                   nn.Conv1d(16, 24, 5, stride=2), nn.ReLU(),
                                   nn.AdaptiveAvgPool1d(6), nn.Flatten(), nn.Linear(144, 64), nn.ReLU())
        self.vehicle = nn.Sequential(nn.Flatten(), nn.Linear(state_size, 48), nn.ReLU(),
                                     nn.Linear(48, 32), nn.ReLU())

    def forward(self, observations):
        return torch.cat((self.lidar(observations["scan"]), self.vehicle(observations["state"])), dim=1)


def make_model(env, cfg, directory, device, learning_starts=None):
    return SAC("MultiInputPolicy", env, device=device, seed=cfg["seed"],
               learning_starts=cfg["learning_starts"] if learning_starts is None else learning_starts,
               buffer_size=cfg["buffer_size"], batch_size=cfg["batch_size"], train_freq=1,
               gradient_steps=1, gamma=.99, learning_rate=3e-4,
               ent_coef="auto_0.02" if cfg.get("residual") else "auto",
               tensorboard_log=str(directory / "tensorboard"),
               policy_kwargs={"features_extractor_class": Encoder, "net_arch": [96, 64]})


def atomic_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2) + "\n")
    temporary.replace(path)


def resources(directory, cfg):
    if shutil.disk_usage(directory).free < cfg["min_disk_gib"] * 2**30:
        raise OSError("Insufficient disk space")
    mem = next(line for line in Path("/proc/meminfo").read_text().splitlines() if line.startswith("MemAvailable:"))
    if int(mem.split()[1]) < cfg["min_ram_mib"] * 1024:
        raise OSError("Insufficient available RAM")


def checkpoint(model, env, directory, cfg, metadata):
    resources(directory, cfg)
    if not all(torch.isfinite(param).all().item() for param in model.policy.parameters()):
        raise FloatingPointError("Nonfinite model parameters")
    checkpoints = directory / "checkpoints"
    checkpoints.mkdir(exist_ok=True)
    suffix = f"{model.num_timesteps}-{time.time_ns()}"
    folder, temporary = checkpoints / suffix, checkpoints / f".{suffix}"
    temporary.mkdir()
    try:
        model.save(temporary / "model")
        model.save_replay_buffer(temporary / "replay.pkl")
        atomic_json(temporary / "state.json", dict(
            metadata, stage=env.stage, difficulty=env.difficulty,
            transitions=model.num_timesteps, updates=model._n_updates, config=cfg,
        ))
        with (temporary / "rng.pkl").open("wb") as handle:
            pickle.dump(dict(python=random.getstate(), numpy=np.random.get_state(),
                             env=env.np_random.bit_generator.state, action_rng=model.action_space.np_random.bit_generator.state,
                             torch=torch.get_rng_state(),
                             cuda=torch.cuda.get_rng_state_all() if model.device.type == "cuda" else None),
                        handle)
        temporary.replace(folder)
        atomic_json(directory / "latest.json", {"checkpoint": str(folder.resolve())})
        for old in sorted((p for p in checkpoints.iterdir() if p.is_dir() and not p.name.startswith(".")),
                          key=lambda p: p.stat().st_mtime, reverse=True)[2:]:
            shutil.rmtree(old)
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)
    return folder


def load(path, env, device):
    model = SAC.load(path / "model.zip", env=env, device=device, force_reset=True)
    model.load_replay_buffer(path / "replay.pkl")
    model.tensorboard_log = str(env.directory / "tensorboard")
    state = json.loads((path / "state.json").read_text())
    env.stage = state["stage"]
    env.difficulty = state["difficulty"]
    with (path / "rng.pkl").open("rb") as handle:
        rng = pickle.load(handle)
    random.setstate(rng["python"])
    np.random.set_state(rng["numpy"])
    env.np_random.bit_generator.state = rng["env"]
    if "action_rng" in rng:
        model.action_space.np_random.bit_generator.state = rng["action_rng"]
    torch.set_rng_state(rng["torch"])
    if rng["cuda"] and model.device.type == "cuda":
        torch.cuda.set_rng_state_all(rng["cuda"])
    return model, state


class ExportActor(nn.Module):
    def __init__(self, actor):
        super().__init__()
        self.actor = actor

    def forward(self, scan, state):
        return self.actor({"scan": scan, "state": state}, deterministic=True)


def export_actor(model, directory, cfg, speed):
    directory.mkdir(exist_ok=True)
    import copy
    actor = ExportActor(copy.deepcopy(model.actor).cpu().eval())
    space = model.observation_space
    sample = tuple(torch.zeros((1, *space[key].shape)) for key in ("scan", "state"))
    traced = torch.jit.trace(actor, sample)
    target = directory / "actor.tmp.pt"
    traced.save(str(target))
    target.replace(directory / "actor.pt")
    atomic_json(directory / "manifest.json", dict(config=cfg, speed_limit=speed,
                                                   transitions=model.num_timesteps))


def evaluate(model, env, counts, seeds, limit, laps, duration, noise=0., stop=lambda: False):
    rows = []
    try:
        for seed in seeds:
            for count in counts:
                if stop():
                    return rows
                env.override = dict(seed=seed, obstacles=count, limit=limit, laps=laps,
                                    duration=duration, noise=noise)
                obs, _ = env.reset()
                elapsed, steps = 0., 0
                while True:
                    if stop():
                        return rows
                    started = time.perf_counter()
                    action, _ = model.predict(obs, deterministic=True)
                    elapsed += time.perf_counter() - started
                    steps += 1
                    obs, _, done, truncated, info = env.step(action)
                    if done or truncated:
                        rows.append(dict(info["race"], model_step=model.num_timesteps,
                                         inference_ms=1000 * elapsed / steps))
                        break
    finally:
        env.override = None
        env.node.send(0., 0.)
        # Validation resets the simulator, so SB3 must acquire a fresh training observation.
        model._last_obs = None
    return rows


def evaluation_score(rows):
    laps = sum(r["laps"] for r in rows)
    progress = min(r["progress"] for r in rows) if not laps else 0.
    return [min(r["laps"] for r in rows), laps, -sum(r["collision"] for r in rows),
            -sum(r["stalled"] for r in rows), progress, -sum(r["best"] or 180. for r in rows) / len(rows),
            -sum(r["steering_reversals"] / max(r["seconds"], .001) for r in rows) / len(rows)]


class Monitor(BaseCallback):
    def __init__(self, env, directory, cfg, state, stop):
        super().__init__()
        self.env, self.directory, self.cfg, self.state, self.stop = env, directory, cfg, state, stop
        self.start = self.last_health = self.last_checkpoint = time.monotonic()
        self.initial_count = None
        self.evaluation_at = (self.start + cfg["evaluation_s"]) - min(
            cfg["evaluation_s"], state.get("evaluation_elapsed", 0.)
        )

    def _on_step(self):
        now = time.monotonic()
        if self.initial_count is None:
            self.initial_count = self.model.num_timesteps - 1
        if now - self.last_health >= 5:
            resources(self.directory, self.cfg)
            if not all(torch.isfinite(param).all().item() for param in self.model.policy.parameters()):
                raise FloatingPointError("NaN or Inf in model")
            status = dict(pid=os.getpid(), status="training", stage=self.env.stage + 1,
                          difficulty=self.env.difficulty, transitions=self.model.num_timesteps,
                          updates=self.model._n_updates, device=str(self.model.device),
                          transitions_per_second=(self.model.num_timesteps-self.initial_count)/(now-self.start),
                          updated=time.time())
            atomic_json(self.directory / "status.json", status)
            self.logger.record("berlin/gradient_updates", self.model._n_updates)
            self.logger.record("berlin/transitions_per_second", status["transitions_per_second"])
            self.logger.record("berlin/curriculum_stage", status["stage"])
            self.logger.dump(self.model.num_timesteps)
            self.last_health = now
        return not self.stop() and now < self.evaluation_at

    def _on_rollout_end(self):
        now = time.monotonic()
        if now - self.last_checkpoint >= self.cfg["checkpoint_s"]:
            self.state["evaluation_elapsed"] = max(0., self.cfg["evaluation_s"] - (self.evaluation_at-now))
            checkpoint(self.model, self.env, self.directory, self.cfg, self.state)
            self.last_checkpoint = now


def validate(model, env, directory, cfg, state, stop):
    stage = env.stage
    counts = ([0], [0], [1], [3], [5], [0, 1, 3, 5])[stage]
    seeds = cfg["validation_seeds"][:2]
    short = evaluate(model, env, counts, seeds, cfg["limits"][stage], 2, 65, float(stage == 5), stop)
    if stop():
        return
    score = evaluation_score(short)
    for r in short:
        append_csv(directory / "validation.csv", dict(phase="short", **r))
    previous = state.get("best_score")
    if previous is None or score > previous:
        state.update(best_score=score, stale_evaluations=0)
        env.difficulty = 1.
        target = directory / f"stage-{stage+1}-best.zip"
        model.save(directory / "stage-best.tmp.zip")
        (directory / "stage-best.tmp.zip").replace(target)
        export_actor(model, directory / f"stage-{stage+1}-actor", cfg, cfg["limits"][stage])
        atomic_json(directory / "best.json", dict(path=str(target), stage=stage+1,
                                                  speed_limit=cfg["limits"][stage], score=score,
                                                  transitions=model.num_timesteps))
    else:
        state["stale_evaluations"] = state.get("stale_evaluations", 0) + 1
        if state["stale_evaluations"] >= 3:
            env.difficulty = max(.70, env.difficulty * .90)
            print("Curriculum training difficulty reduced", env.difficulty, flush=True)
    fast_enough = (stage != 1 or max(r["best"] or 180. for r in short) <= 16.)
    if (all(r["laps"] >= 2 and not r["collision"] and not r["stalled"] for r in short)
            and fast_enough):
        if stage < 5:
            env.stage += 1
            env.difficulty = 1.
            state.update(best_score=None, stale_evaluations=0)
        else:
            long = evaluate(model, env, [1, 3, 5], cfg["validation_seeds"], cfg["limits"][stage], 10, 180, 1., stop)
            if stop():
                return
            for r in long:
                append_csv(directory / "validation.csv", dict(phase="long", **r))
            score = evaluation_score(long)
            if "best_long" not in state or score > state["best_long"]:
                state["best_long"] = score
                model.save(directory / "best-long.tmp.zip")
                (directory / "best-long.tmp.zip").replace(directory / "best-long.zip")
                export_actor(model, directory / "best-long-actor", cfg, cfg["limits"][stage])
            if all(r["laps"] == 10 and not r["collision"] and (r["best"] or 180.) <= 10.
                   for r in long) and not (directory / "target-achieved.zip").exists():
                model.save(directory / "target-achieved.zip")
                export_actor(model, directory / "target-achieved-actor", cfg, cfg["limits"][stage])
    state["evaluation_elapsed"] = 0.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--eval", type=Path, help="Evaluate a fixed checkpoint on final test seeds")
    parser.add_argument("--eval-limit", type=float, default=9.5)
    args = parser.parse_args()
    cfg = json.loads(Path(os.environ.get("BERLIN_RL_CONFIG", Path(__file__).with_name("config.json"))).read_text())
    directory = args.directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    os.environ.setdefault("ROS_DOMAIN_ID", str(cfg["domain"]))
    domain = int(os.environ["ROS_DOMAIN_ID"])
    domain_lock = Path(tempfile.gettempdir()) / f"berlin-sac-domain-{domain}.lock"
    with (directory / "session.lock").open("w") as lock, domain_lock.open("w") as exclusive_domain:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.flock(exclusive_domain, fcntl.LOCK_EX | fcntl.LOCK_NB)
        status_file = directory / "status.json"
        previous_status = json.loads(status_file.read_text()) if status_file.is_file() else {}
        atomic_json(status_file, dict(pid=os.getpid(), status="starting", device=args.device))
        retries = 0
        while not stop:
            env = model = None
            state = {}
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
            try:
                env = BerlinEnv(cfg, directory)
                latest = directory / "latest.json"
                if args.eval:
                    model = SAC.load(args.eval, device=args.device)
                    for row in evaluate(model, env, [1, 3, 5], cfg["test_seeds"], args.eval_limit, 10, 180, stop=lambda: stop):
                        print(json.dumps(row), flush=True)
                    break
                if latest.exists():
                    path = Path(json.loads(latest.read_text())["checkpoint"])
                    model, state = load(path, env, args.device)
                    if (previous_status.get("status") == "validating"
                            and previous_status.get("transitions") == model.num_timesteps):
                        state["evaluation_elapsed"] = cfg["evaluation_s"]
                    if state["config"] != cfg:
                        raise ValueError("Checkpoint and configuration differ")
                else:
                    model = make_model(env, cfg, directory, args.device)
                while not stop:
                    monitor = Monitor(env, directory, cfg, state, lambda: stop)
                    model.learn(1000000, callback=monitor, reset_num_timesteps=False, tb_log_name="SAC")
                    if stop:
                        break
                    state["evaluation_elapsed"] = cfg["evaluation_s"]
                    checkpoint(model, env, directory, cfg, state)
                    atomic_json(directory / "status.json", dict(
                        pid=os.getpid(), status="validating", stage=env.stage+1,
                        transitions=model.num_timesteps, updates=model._n_updates, device=args.device))
                    validate(model, env, directory, cfg, state, lambda: stop)
                    checkpoint(model, env, directory, cfg, state)
                    retries = 0
                checkpoint(model, env, directory, cfg, state)
                break
            except (RuntimeError, TimeoutError, OSError, ValueError, FloatingPointError, TypeError) as error:
                print(traceback.format_exc(), flush=True)
                if env is not None and env.manager_temp is not None:
                    manager_log = Path(env.manager_temp.name) / "manager.log"
                    if manager_log.is_file():
                        shutil.copyfile(manager_log, directory / "last-manager-error.log")
                retries += 1
                fatal = isinstance(error, (OSError, FloatingPointError, ValueError, TypeError)) or "out of memory" in str(error).lower()
                if fatal or retries >= cfg["stop_after_restarts"] or stop or args.eval:
                    atomic_json(directory / "status.json", dict(pid=os.getpid(), status="error", error=str(error)))
                    raise
                time.sleep(2)
            finally:
                if env is not None:
                    env.close()
                rclpy.try_shutdown()
        atomic_json(directory / "status.json", dict(pid=os.getpid(), status="stopped",
                                                    transitions=model.num_timesteps if model else 0))


if __name__ == "__main__":
    main()
