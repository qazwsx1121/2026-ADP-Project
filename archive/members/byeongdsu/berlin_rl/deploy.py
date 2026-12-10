"""Offline fixed SAC actor. ROS subscriptions are all sensor topics."""
import argparse
import json
import signal
import time
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
import torch

from sensors import Sensors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("actor", type=Path, help="Exported actor directory containing actor.pt and manifest.json")
    args = parser.parse_args()
    metadata = json.loads((args.actor / "manifest.json").read_text())
    cfg, speed = metadata["config"], float(metadata["speed_limit"])
    torch.set_num_threads(1)
    model = torch.jit.load(str(args.actor / "actor.pt"), map_location="cpu").eval()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Sensors(cfg)
    last = 0.
    stale = True
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.01)
            if time.monotonic() - last < cfg["control_period"]:
                continue
            last = time.monotonic()
            if node.count_publishers("/drive") != 1:
                continue
            if not node.ready():
                node.send(0., 0.)
                if not stale:
                    node.history.clear()
                stale = True
                continue
            stale = False
            try:
                obs = node.observation()
            except RuntimeError:
                node.history.clear()
                node.send(0., 0.)
                continue
            with torch.inference_mode():
                action = model(torch.from_numpy(obs["scan"][None]), torch.from_numpy(obs["state"][None]))
            node.action(action.numpy()[0], speed)
    finally:
        if rclpy.ok() and node.count_publishers("/drive") == 1:
            node.send(0., 0.)
            node.drive.wait_for_all_acked(Duration(seconds=.5))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
