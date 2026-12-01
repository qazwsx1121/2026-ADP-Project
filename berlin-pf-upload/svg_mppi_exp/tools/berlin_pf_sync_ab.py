#!/usr/bin/env python3
"""Run paired offline localization replays, never a live simulator."""
import argparse
import os
from pathlib import Path
import re
import signal
import subprocess
import time


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(8)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("launch", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--domain", default=130, type=int)
    args = parser.parse_args()
    bag, launch = args.bag.resolve(strict=True), args.launch.resolve(strict=True)
    args.output.mkdir(parents=True)
    probe = Path(__file__).resolve().parent / "berlin_pf_offline"
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1")
    for pair in range(1, 4):
        # Reverse the middle pair to reduce correlation with warmup and background load.
        modes = ("synced", "baseline") if pair == 2 else ("baseline", "synced")
        for mode in modes:
            print(f"Starting {mode} {pair}", flush=True)
            folder = (args.output / f"{mode}_{pair}").resolve()
            folder.mkdir()
            measured = dict(env, BERLIN_PF_AB_MODE=mode, BERLIN_PF_AB_DIR=str(folder),
                            BERLIN_PF_AB_SEED=str(202600 + pair),
                            PYTHONPATH=str(probe) + ":" + env.get("PYTHONPATH", ""))

            def spawn(name, command, process_env=env):
                with (folder / f"{name}.log").open("w") as log:
                    return subprocess.Popen(command, env=process_env, stdout=log,
                                            stderr=subprocess.STDOUT, start_new_session=True)

            loc = spawn("launch", ["ros2", "launch", str(launch)], measured)
            rec = player = None
            try:
                for _ in range(25):
                    check = subprocess.run(["ros2", "topic", "info", "/initialpose", "--no-daemon"],
                                           env=env, capture_output=True, text=True, timeout=10)
                    if "Subscription count: 1" in check.stdout:
                        break
                    if loc.poll() is not None:
                        raise RuntimeError(f"Localization exited, see {folder}")
                    time.sleep(.4)
                else:
                    raise RuntimeError(f"No PF /initialpose subscriber, see {folder}")
                rec = spawn("record", ["ros2", "bag", "record", "-o", str(folder/"out"),
                                       "/pf/pose/odom", "/early_fusion/odom", "/tf"])
                player = spawn("play", ["ros2", "bag", "play", str(bag), "--clock", "200",
                                        "--delay", "2", "--rate", "0.5", "--disable-keyboard-controls"])
                if player.wait(120):
                    raise RuntimeError(f"Playback failed, see {folder}")
                time.sleep(.5)
            finally:
                for proc in (player, rec, loc):
                    stop(proc)
            log = (folder/"launch.log").read_text()
            rows = (folder/"updates.csv").read_text().splitlines()
            assert len(rows) > 1 and log.count("SETTING POSE") == 1
            assert (folder/"out/metadata.yaml").is_file()
            print(f"Completed {mode} {pair}: {len(rows)-1} PF updates", flush=True)


if __name__ == "__main__":
    main()
