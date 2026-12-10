"""Load a fixed residual actor and publish only speed-reference corrections."""
import argparse
import json
from pathlib import Path
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import torch

from train import ResidualSensors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("actor_directory", type=Path)
    args = parser.parse_args()
    cfg = json.loads((args.actor_directory / "manifest.json").read_text())["config"]
    actor = torch.jit.load(str(args.actor_directory / "actor.pt"), map_location="cpu").eval()
    torch.set_num_threads(1)
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ResidualSensors(cfg)
    last = 0.
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.01)
            if time.monotonic() - last < cfg["control_period"]:
                continue
            last = time.monotonic()
            if not node.ready() or node.count_publishers("/drive") != 1:
                node.send(0., 0.)
                node.history.clear()
                continue
            try:
                obs = node.observation()
                with torch.inference_mode():
                    action = actor(torch.from_numpy(obs["scan"][None]), torch.from_numpy(obs["state"][None]))
                node.action(action.numpy()[0], 6.2)
            except (RuntimeError, ValueError):
                node.send(0., 0.)
                node.history.clear()
    finally:
        if rclpy.ok():
            node.send(0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
