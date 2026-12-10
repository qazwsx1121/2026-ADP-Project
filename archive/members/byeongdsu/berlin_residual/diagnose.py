"""Paired 2047 replay with full planner diagnostics and a frozen policy."""
import json
from pathlib import Path
import sys

import rclpy
import torch

from train import HERE, ResidualEnv, ZeroResidual, append_csv, learner


def run_pairs(output, checkpoint):
    cfg = json.loads((HERE / "config.json").read_text())
    model = learner.SAC.load(checkpoint, device="cpu")
    for repeat in (1, 2):
        for name in ("zero", "saved", "gated"):
            directory = output / f"{repeat}-{name}"
            env = ResidualEnv(dict(cfg, diagnostics=True, clearance_gate=name == "gated"), directory)
            try:
                policy = ZeroResidual(model) if name == "zero" else model
                rows = learner.evaluate(policy, env, [5], [2047], 6.2, 10, 180)
                row = dict(repeat=repeat, variant=name, **rows[0])
                append_csv(output / "paired.csv", row)
                print(json.dumps(row), flush=True)
            finally:
                env.close()


if __name__ == "__main__":
    torch.set_num_threads(1)
    rclpy.init()
    try:
        run_pairs(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
    finally:
        rclpy.try_shutdown()
