#!/usr/bin/env python3
"""Evaluate graph and SVG-MPPI in an isolated course ROS graph."""
import argparse
import csv
import hashlib
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.node import Node
from std_msgs.msg import Int32, String


FIELDS = ("controller", "seed", "obstacles", "status", "consecutive_clean_laps",
          "best_clean_lap_s", "end", "elapsed_s", "run_directory")


class EvaluationError(RuntimeError):
    pass


class Observer(Node):
    def __init__(self, obstacles, publisher):
        super().__init__("berlin_eval_observer")
        self.obstacles = obstacles
        self.publisher = publisher
        self.layout = None
        self.saw_odom = False
        self.start = self.last_drive = self.end_time = None
        self.finish = None
        self.lap = 0
        self.contact = None
        self.create_subscription(Odometry, "/car_state/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(AckermannDriveStamped, "/drive", self.drive, qos_profile_sensor_data)
        self.create_subscription(Int32, "/sim/lap_count", self.on_lap, 10)
        self.create_subscription(String, "/sim/collision", self.on_collision, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseArray, "/sim/obstacles", self.on_layout, qos)

    def odom(self, _):
        self.saw_odom = True

    def drive(self, msg):
        self.last_drive = time.monotonic()
        if self.start is None and msg.drive.speed > 0:
            self.start = self.last_drive

    def on_layout(self, layout):
        if len(layout.poses) == self.obstacles and self.layout is None:
            self.layout = [[p.position.x, p.position.y, p.position.z,
                            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
                           for p in layout.poses]

    def on_collision(self, msg):
        self.contact = msg.data
        if self.start is not None and self.finish is None and msg.data in ("wall", "obstacle"):
            self.end_time, self.finish = time.monotonic(), "collision_" + msg.data

    def on_lap(self, msg):
        self.lap = msg.data
        if self.start is not None and self.finish is None and self.lap >= 10:
            self.end_time, self.finish = time.monotonic(), "lap_limit"

    def endpoints(self):
        def names(infos):
            return sorted(info.node_name for info in infos)
        return {
            "drive_publishers": names(self.get_publishers_info_by_topic("/drive")),
            "drive_subscribers": names(self.get_subscriptions_info_by_topic("/drive")),
            "odom_publishers": names(self.get_publishers_info_by_topic("/car_state/odom")),
            "odom_subscribers": names(self.get_subscriptions_info_by_topic("/car_state/odom")),
            "pf_publishers": names(self.get_publishers_info_by_topic("/pf/viz/inferred_pose")),
            "pf_subscribers": names(self.get_subscriptions_info_by_topic("/pf/viz/inferred_pose")),
        }


def stop(child):
    if child.poll() is not None:
        return
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        os.killpg(child.pid, sig)
        try:
            child.wait(grace)
            return
        except subprocess.TimeoutExpired:
            continue


def wait(node, predicate, seconds, context, processes):
    deadline = time.monotonic() + seconds
    while not predicate():
        for label, child in processes.items():
            if child.poll() is not None:
                raise EvaluationError(f"{label}_exit_{child.returncode}")
        if time.monotonic() >= deadline:
            raise EvaluationError(context + "_timeout")
        rclpy.spin_once(node, timeout_sec=0.05)


def latest_score(folder):
    matches = sorted(folder.glob("race_result_*.json"))
    return json.loads(matches[-1].read_text()) if matches else None


def run(args, controller, seed, obstacles, duration, folder):
    folder.mkdir(parents=True)
    node_name = "berlin_graph" if controller == "graph" else "svg_mppi"
    row = dict(controller=controller, seed=seed, obstacles=obstacles, run_directory=str(folder))
    children = {}
    observation = Observer(obstacles, node_name)
    evidence = {}
    env = dict(os.environ, DISPLAY="", OPENBLAS_NUM_THREADS="1", PYTHONUNBUFFERED="1")

    def launch(name, command):
        with (folder / f"{name}.log").open("w") as log:
            children[name] = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True)

    def alive():
        return {k: p for k, p in children.items() if k != "init"}

    try:
        launch("base", ["ros2", "launch", "stack_master", "base_system_launch.xml",
                        "map_name:=berlin", "pose_source:=pf"])
        wait(observation, lambda: "particle_filter" in [n.node_name for n in
             observation.get_subscriptions_info_by_topic("/initialpose")],
             65, "pf_initialpose_subscription", alive())

        launch("init", ["python3", str(args.init), "--source", "map",
                        f"--x={args.x}", f"--y={args.y}", f"--yaw={args.yaw}"])
        try:
            code = children["init"].wait(55)
        except subprocess.TimeoutExpired as exc:
            raise EvaluationError("map_initialization_timeout") from exc
        if code:
            raise EvaluationError(f"map_initialization_exit_{code}")
        wait(observation, lambda: observation.saw_odom, 12, "pf_republished_odom", alive())

        launch("race", ["ros2", "launch", "race_manager", "race_manager_launch.xml",
                        "map_name:=berlin", f"num_obstacles:={obstacles}", f"seed:={seed}",
                        f"log_dir:={folder}", "plot:=false"])
        wait(observation, lambda: observation.layout is not None and latest_score(folder) is not None
             and observation.contact is not None, 60, "course_ready", alive())
        if observation.contact != "none":
            raise EvaluationError("collision_before_start")

        if controller == "graph":
            cmd = ["python3", str(Path(__file__).with_name("ros_node.py"))]
        else:
            cmd = ["ros2", "launch", "svg_mppi", "svg_mppi_launch.xml", "mpc_mode:=svg_mppi",
                   f"params:={args.baseline_params}"]
        launch("controller", cmd)
        wait(observation, lambda: observation.start is not None, 45, "first_positive_drive", alive())

        until = observation.start + duration
        next_check = 0.0
        unknown_since = None
        while observation.finish is None:
            now = time.monotonic()
            if now >= next_check:
                endpoints = observation.endpoints()
                drive = endpoints["drive_publishers"]
                invalid = (drive != [node_name]
                           or "bridge" not in endpoints["drive_subscribers"]
                           or endpoints["odom_publishers"] != ["frenet_odom_republisher"]
                           or node_name not in endpoints["odom_subscribers"]
                           or endpoints["pf_publishers"] != ["particle_filter"]
                           or "frenet_odom_republisher" not in endpoints["pf_subscribers"])
                unresolved = any("_NODE_NAME_UNKNOWN_" in names for names in endpoints.values())
                if invalid and unresolved and len(drive) == 1:
                    unknown_since = now if unknown_since is None else unknown_since
                if invalid and (len(drive) != 1 or not unresolved or now - unknown_since > 1.5):
                    evidence["invalid_topics"] = endpoints
                    raise EvaluationError("unexpected_pf_or_drive_graph")
                if not invalid:
                    unknown_since = None
                    evidence["topics"] = endpoints
                next_check = now + .5
            if now >= until:
                observation.finish, observation.end_time = "time_limit", until
                break
            if observation.last_drive is not None and now - observation.last_drive > 2:
                raise EvaluationError("drive_stream_lost")
            for label, child in alive().items():
                if child.poll() is not None:
                    raise EvaluationError(f"{label}_exit_{child.returncode}")
            rclpy.spin_once(observation, timeout_sec=min(.05, max(0., until-now)))
        if "topics" not in evidence:
            raise EvaluationError("no_resolved_pf_and_drive_graph")
        row.update(status="completed", end=observation.finish,
                   elapsed_s=round(observation.end_time - observation.start, 3))
    except (EvaluationError, OSError, ValueError) as err:
        row.update(status="error", end=str(err))
    finally:
        evidence.update(layout=observation.layout, start_monotonic_s=observation.start,
                        end_monotonic_s=observation.end_time)
        for name in ("controller", "race", "base", "init"):
            if name in children:
                stop(children[name])
        observation.destroy_node()
        (folder / "evidence.json").write_text(json.dumps(evidence, indent=2))

    if row["status"] == "completed":
        data = latest_score(folder)
        if data is None or data["seed"] != seed or data["map"] != "berlin":
            row.update(status="error", end="missing_or_mismatched_race_result")
        elif row["end"].startswith("collision_") and not data["collision_events"]:
            row.update(status="error", end="collision_not_confirmed_by_scorer")
        elif data.get("teleports"):
            row.update(status="error", end="teleport_after_initialization")
        else:
            clean = []
            first_hit = data["collision_events"][0]["lap"] if data["collision_events"] else None
            for lap in data["laps"]:
                if lap["partial"] or lap["total"] or (first_hit is not None and lap["lap"] > first_hit):
                    break
                clean.append(float(lap["time"]))
            row.update(consecutive_clean_laps=len(clean), best_clean_lap_s=min(clean, default=None))
    (folder / "result.json").write_text(json.dumps(row, indent=2))
    return row, evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--init", type=Path, required=True)
    parser.add_argument("--baseline-params", type=Path, required=True)
    parser.add_argument("--seeds", nargs=3, type=int, default=(2026, 7, 31))
    parser.add_argument("--pilot-only", action="store_true")
    parser.add_argument("--smoke-only", action="store_true")
    parser.add_argument("--x", type=float, default=.50)
    parser.add_argument("--y", type=float, default=1.25)
    parser.add_argument("--yaw", type=float, default=-.70)
    args = parser.parse_args()
    if len(set(args.seeds)) != 3 or any(s < 0 for s in args.seeds):
        parser.error("select three distinct nonnegative seeds")
    if not all(p.is_file() for p in (args.init, args.baseline_params)):
        parser.error("initialization script and baseline YAML must exist")
    if not os.environ.get("ROS_DOMAIN_ID") or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("set a dedicated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1")
    args.output = args.output.resolve()
    args.output.mkdir(parents=True)
    root = args.output
    rclpy.init(args=[])
    try:
        probe = Observer(0, "")
        try:
            for _ in range(12):
                rclpy.spin_once(probe, timeout_sec=.05)
            if set(probe.get_node_names()) - {"berlin_eval_observer", "_ros2cli_daemon"}:
                raise EvaluationError("evaluation ROS domain already in use")
        finally:
            probe.destroy_node()

        def publish(row):
            print(json.dumps(row, ensure_ascii=False), flush=True)

        for item in (args.baseline_params, args.init, *[Path(__file__).with_name(f) for f in
                      ("run_evaluation.py", "graph_planner.py", "ros_node.py")]):
            with (root/"input_hashes.txt").open("a") as file:
                file.write(f"{hashlib.sha256(item.read_bytes()).hexdigest()}  {item}\n")
        smoke, _ = run(args, "graph", args.seeds[0], 0, 12, root/"smoke")
        publish(smoke)
        if smoke["status"] != "completed" or smoke["end"] != "time_limit":
            raise EvaluationError("graph smoke test failed")
        if args.smoke_only:
            return
        pilot = (args.seeds[0], 3)
        remainder = [p for p in itertools.product(args.seeds, (1, 3, 5)) if p != pilot]
        cases = [pilot] if args.pilot_only else [pilot, *remainder]
        with (root/"results.csv").open("x", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=FIELDS)
            writer.writeheader()
            for index, (seed, obstacles) in enumerate(cases):
                order = ("graph", "svg") if index % 2 else ("svg", "graph")
                paired = [run(args, c, seed, obstacles, 180, root/f"{seed}_{obstacles}_{c}")
                          for c in order]
                if all(row["status"] == "completed" for row, _ in paired):
                    if paired[0][1]["layout"] != paired[1][1]["layout"]:
                        for row, _ in paired:
                            for key in ("best_clean_lap_s", "consecutive_clean_laps"):
                                row.pop(key, None)
                            row.update(status="error", end="initial_obstacle_layout_mismatch")
                            (Path(row["run_directory"])/"result.json").write_text(json.dumps(row, indent=2))
                for row, _ in paired:
                    writer.writerow(row)
                    publish(row)
                file.flush()
                if index == 0 and any(row["status"] != "completed" for row, _ in paired):
                    raise EvaluationError("pilot pair failed infrastructure checks")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()

