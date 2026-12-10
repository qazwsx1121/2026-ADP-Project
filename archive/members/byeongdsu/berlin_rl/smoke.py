"""Smoke tests against the installed Berlin simulator."""
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
import torch

from environment import BerlinEnv
from learner import checkpoint, load, make_model


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    cfg = json.loads(Path(__file__).with_name("config.json").read_text())
    cfg.update(learning_starts=8, buffer_size=512, batch_size=64)
    torch.set_num_threads(1)
    rclpy.init()
    env = BerlinEnv(cfg, args.directory)
    try:
        env.override = dict(seed=78, obstacles=0, limit=5., duration=35, laps=2, noise=0.)
        obs, _ = env.reset(seed=78)
        assert env.observation_space.contains(obs)
        initial = env.current_gt()
        for _ in range(8):
            env.step(np.array([0., .15], np.float32))
        moved = math.dist(initial[:2], env.current_gt()[:2])
        assert moved > .1, moved
        for _ in range(100):
            _, _, done, truncated, info = env.step(np.array([0., .8], np.float32))
            if done or truncated:
                break
        assert info["race"]["collision"] == 1, info
        env.override = dict(seed=79, obstacles=1, limit=3.2, duration=35, laps=2, noise=0.)
        env.reset(seed=79)
        assert env.placed == 1
        env.override = None
        assert env.collision == "none" and env.laps == 0
        assert math.dist(env.current_gt()[:2], env.start[:2]) < .20
        print("Verified motion, collision and reset", moved, info["race"]["collision_kind"], flush=True)
        model = make_model(env, cfg, args.directory, args.device, learning_starts=8)
        before = next(model.actor.parameters()).detach().cpu().clone()
        start = time.monotonic()
        model.learn(32)
        duration = time.monotonic() - start
        assert model._n_updates > 0 and not torch.equal(before, next(model.actor.parameters()).detach().cpu())
        saved = checkpoint(model, env, args.directory, cfg, {})
        restored, state = load(saved, env, args.device)
        assert restored.num_timesteps == model.num_timesteps and restored._n_updates == model._n_updates
        assert restored.replay_buffer.size() == model.replay_buffer.size()
        assert torch.equal(next(restored.actor.parameters()).detach().cpu(), next(model.actor.parameters()).detach().cpu())
        restored.learn(8, reset_num_timesteps=False)
        assert restored.num_timesteps == 40 and restored._n_updates > model._n_updates
        print(f"Smoke OK: {args.device}, {32/duration:.2f} transitions/s, "
              f"{model._n_updates} updates, resumed {restored.num_timesteps}/{restored._n_updates}", flush=True)
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
