"""Run the school simulator in a dedicated ROS domain, gated by terminal input."""

import json
import os
from pathlib import Path
import select
import signal
import shutil
import subprocess
import sys
import time
import zipfile

import yaml


def check_map():
    prefix = Path(subprocess.check_output(["ros2", "pkg", "prefix", "stack_master"], text=True).strip())
    target = (prefix / "../../stack_master/maps/berlin").resolve()
    with open("map-check.log", "w", buffering=1) as log:
        def record(message):
            print(message, file=log)
            print(message, flush=True)

        record(f"Launch map directory: {target}")
        candidates = [p.parent for root in (prefix.parents[1], Path("/home"), Path("/root"))
                      if root.exists() for p in root.rglob("berlin.yaml") if p.is_file()]
        candidates.append(Path("original").resolve())
        candidates.extend(p.parent.resolve() for p in Path("donors").rglob("berlin.yaml"))
        candidates = list(dict.fromkeys(candidates))
        for folder in candidates:
            record(f"Map candidate: {folder} ({', '.join(sorted(p.name for p in folder.iterdir())) if folder.is_dir() else 'absent'})")
        names = ("berlin.yaml", "berlin.png", "global_waypoints.json", "speed_scaling.yaml")
        missing = [name for name in names if not (target / name).is_file()]
        record(f"Missing: {', '.join(missing) or 'none'}")
        if missing:
            original = next((p for p in candidates if p != target and p.name == "berlin"
                             and all((p / name).is_file() for name in names)), None)
            if original is None and missing == ["berlin.png"]:
                current = yaml.safe_load((target / "berlin.yaml").read_text())
                keys = ("resolution", "origin", "negate", "occupied_thresh", "free_thresh")
                for folder in candidates:
                    if folder == target or not all((folder / n).is_file() for n in names[:2]):
                        continue
                    candidate = yaml.safe_load((folder / "berlin.yaml").read_text())
                    if current.get("image") == candidate.get("image") == "berlin.png" and all(
                        key in current and current[key] == candidate.get(key) for key in keys
                    ):
                        original = folder
                        break
            if original is None:
                from berlin_school_map import prepare_fallback

                original = prepare_fallback(target, missing, record)
            target.mkdir(parents=True, exist_ok=True)
            for name in missing:
                with (original / name).open("rb") as src, (target / name).open("xb") as dst:
                    shutil.copyfileobj(src, dst)
                record(f"Restored {name} from {original}")
            if (original / "berlin_orig.yaml").is_file():
                raw = yaml.safe_load((original / "berlin_orig.yaml").read_text())["image"]
                if Path(raw).name != raw:
                    raise RuntimeError(f"Unexpected raw Berlin raster path: {raw}")
                for name in (raw, "berlin_orig.yaml"):
                    if not (target / name).exists() and (original / name).is_file():
                        shutil.copyfile(original / name, target / name)
                        record(f"Restored {name} from {original}")
        config = yaml.safe_load((target / "berlin.yaml").read_text())
        if not (target / config["image"]).is_file():
            raise RuntimeError(f"YAML image is missing: {config['image']}")
        raw_yaml = target / "berlin_orig.yaml"
        if raw_yaml.is_file():
            raw_image = yaml.safe_load(raw_yaml.read_text())["image"]
            record(f"Preferred raw YAML: {raw_yaml} (image: {raw_image})")
            if not (target / raw_image).is_file():
                raise RuntimeError(f"Raw Berlin image is missing: {raw_image}")


def collect_previous_logs(evidence):
    import re

    ros_logs = Path.home() / ".ros/log"
    pattern = re.compile(r"berlin.*\.(png|yaml)|exit code -4\b|illegal instruction|invalid opcode|range_libc", re.I)
    files = sorted((p for p in ros_logs.rglob("*.log") if p.is_file()),
                   key=lambda p: p.stat().st_mtime, reverse=True)[:300]
    with (evidence / "previous-ros-errors.log").open("w") as output:
        for path in files:
            with path.open(errors="replace") as log:
                for number, line in enumerate(log, 1):
                    if pattern.search(line):
                        print(f"{path}:{number}: {line.rstrip()}", file=output)


def probe_range_libc(evidence, filename="pf-range-libc.log"):
    code = """
import importlib.util
import numpy as np
from nav_msgs.msg import OccupancyGrid

spec = importlib.util.find_spec("range_libc")
print("range_libc:", spec.origin if spec else "missing", flush=True)
import range_libc
print("range_libc import OK", flush=True)
grid = OccupancyGrid()
grid.info.width = grid.info.height = 32
grid.info.resolution = 1.0
grid.info.origin.orientation.w = 1.0
grid.data = [100 if x in (0, 31) or y in (0, 31) else 0
             for y in range(32) for x in range(32)]
occupancy = range_libc.PyOMap(grid)
marcher = range_libc.PyRayMarching(occupancy, 32)
queries = np.array([[16, 16, 0]], dtype=np.float32)
ranges = np.empty(1, dtype=np.float32)
marcher.calc_range_many(queries, ranges)
assert np.isfinite(ranges[0]) and 10 <= ranges[0] <= 20, ranges
print("range_libc ray march OK:", ranges, flush=True)
"""
    with (evidence / filename).open("w", buffering=1) as log:
        try:
            result = subprocess.run([sys.executable, "-X", "faulthandler", "-c", code],
                                    stdout=log, stderr=subprocess.STDOUT, timeout=20)
            print(f"RangeLibc probe exit code: {result.returncode}", file=log)
            print(f"RangeLibc probe exit code: {result.returncode} (evidence/{filename})")
            return result.returncode
        except subprocess.TimeoutExpired:
            print("RangeLibc probe timed out", file=log)
            return None


def repair_range_libc(evidence):
    previous = sorted(
        Path("/tmp").glob("berlin-school-*/range-libc-build/pywrapper/range_libc*.so"),
        key=lambda path: path.stat().st_mtime, reverse=True,
    )
    inherited_path = os.environ.get("PYTHONPATH")
    if previous:
        os.environ["PYTHONPATH"] = os.pathsep.join(filter(None, (str(previous[0].parent), inherited_path)))
        if probe_range_libc(evidence, "pf-range-libc-reuse.log") == 0:
            return
        if inherited_path is None:
            os.environ.pop("PYTHONPATH", None)
        else:
            os.environ["PYTHONPATH"] = inherited_path
    code = probe_range_libc(evidence)
    if code == 0:
        return
    if code != -signal.SIGILL:
        raise RuntimeError("RangeLibc probe failed; see evidence/pf-range-libc.log")
    pf = Path(subprocess.check_output(["ros2", "pkg", "prefix", "particle_filter"], text=True).strip())
    source = pf.parents[1] / "particle_filter/range_libc"
    build = evidence.parent / "range-libc-build"
    shutil.copytree(source, build, ignore=shutil.ignore_patterns("build", "*.so", "__pycache__", ".git"))
    wrapper = build / "pywrapper"
    setup = wrapper / "setup.py"
    setup.write_text(setup.read_text().replace("-march=native", "-march=x86-64"))
    print("Rebuilding RangeLibc in a session-local x86-64 overlay.")
    with (evidence / "pf-range-libc-build.log").open("w") as log:
        subprocess.run([sys.executable, "setup.py", "build_ext", "--inplace"],
                       cwd=wrapper, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=600)
    os.environ["PYTHONPATH"] = os.pathsep.join(
        filter(None, (str(wrapper), os.environ.get("PYTHONPATH")))
    )
    if probe_range_libc(evidence, "pf-range-libc-rebuilt.log") != 0:
        raise RuntimeError("Rebuilt RangeLibc failed its probe; see evidence/pf-range-libc-rebuilt.log")


def main():
    evidence = Path("evidence").resolve()
    evidence.mkdir()
    obstacles = int(os.environ.get("BERLIN_OBSTACLES", "0"))
    timed_run = obstacles == 5
    os.environ.update(
        ROS_DOMAIN_ID="78", ROS_LOCALHOST_ONLY="1", PYTHONFAULTHANDLER="1",
        OPENBLAS_NUM_THREADS="1", PYTHONUNBUFFERED="1", ROS_LOG_DIR=str(evidence / "ros"),
    )
    with (evidence / "system.log").open("w") as log:
        for cmd in (["uname", "-a"], ["lscpu"], ["cat", "/proc/sys/kernel/core_pattern"],
                    ["ros2", "pkg", "executables", "particle_filter"]):
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=False)
    collect_previous_logs(evidence)
    check_map()
    repair_range_libc(evidence)
    if shutil.which("xdpyinfo"):
        subprocess.run(["xdpyinfo"], stdout=subprocess.DEVNULL, check=True)
    with zipfile.ZipFile("planner.zip") as bundle:
        bundle.extractall("project")
    source = Path("project/Graph-Planner").resolve()
    sys.path.insert(0, str(source))

    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from run_evaluation import Observer, latest_score, stop, wait
    from ros_node import GraphController
    from std_msgs.msg import String

    class CollisionStopController(GraphController):
        def __init__(self):
            super().__init__()
            self.stopped = False
            self.collision_kind = None
            self.create_subscription(String, "/sim/collision", self.on_collision, qos_profile_sensor_data)

        def on_collision(self, message):
            if message.data in ("wall", "obstacle") and not self.stopped:
                self.stopped = True
                self.collision_kind = message.data
                self.get_logger().info(f"Collision ({message.data}). Holding zero speed.")
                self.control()

        def control(self):
            if self.stopped:
                command = AckermannDriveStamped()
                command.header.stamp = self.get_clock().now().to_msg()
                self.drive.publish(command)
            else:
                super().control()

    children = {}

    def launch(name, *args):
        children[name] = subprocess.Popen(args, stdin=subprocess.DEVNULL, start_new_session=True)
        return children[name]

    def no_launch_failures():
        for name, child in children.items():
            if child.poll() is not None:
                raise RuntimeError(f"{name} exited: {child.returncode}")

    rclpy.init(args=sys.argv[1:])
    observer = Observer(obstacles, "berlin_graph")
    odom = {"latest": None}

    def ground_truth(message):
        point = message.pose.pose.position
        odom["latest"] = (point.x, point.y)

    observer.create_subscription(Odometry, "/car_state/odom_GT", ground_truth, qos_profile_sensor_data)
    controller = None
    try:
        for _ in range(15):
            rclpy.spin_once(observer, timeout_sec=0.1)
        other_nodes = set(observer.get_node_names()) - {"berlin_eval_observer", "_ros2cli_daemon"}
        if other_nodes:
            raise RuntimeError(f"ROS domain 78 already in use: {sorted(other_nodes)}")
        launch("base", "ros2", "launch", "stack_master", "base_system_launch.xml",
               "map_name:=berlin", "pose_source:=pf", "sim:=True")
        wait(observer, lambda: any(
            item.node_name == "particle_filter" for item in
            observer.get_subscriptions_info_by_topic("/initialpose")
        ), 65, "pf_initialpose_subscription", children)
        init = subprocess.Popen(
            [sys.executable, str(source / "init_pf_pose.py"), "--source", "map",
             "--x=0.50", "--y=1.25", "--yaw=-0.70"], stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        try:
            if init.wait(55) != 0:
                raise RuntimeError("PF pose initialization failed")
        finally:
            stop(init)
        wait(observer, lambda: observer.saw_odom, 12, "pf_republished_odom", children)
        launch("race", "ros2", "launch", "race_manager", "race_manager_launch.xml",
               "map_name:=berlin", f"num_obstacles:={obstacles}", "seed:=2026",
               f"log_dir:={evidence}", "plot:=false")
        wait(observer, lambda: observer.layout is not None and observer.contact is not None
             and latest_score(evidence) is not None, 60, "course_ready", children)
        score_path = sorted(evidence.glob("race_result_*.json"))[-1]
        launch("report", "ros2", "run", "race_manager", "report", str(score_path), "--watch")
        if not any(name.startswith("rviz") for name in observer.get_node_names()):
            gym = Path(subprocess.check_output(
                ["ros2", "pkg", "prefix", "--share", "f1tenth_gym_ros"], text=True
            ).strip())
            config = next(iter(sorted(gym.rglob("*.rviz"))), None)
            launch("rviz", "rviz2", *(["-d", str(config)] if config else []))

        def check_start():
            endpoints = observer.endpoints()
            (evidence / "topics-before-start.json").write_text(json.dumps(endpoints, indent=2))
            if (observer.contact != "none" or endpoints["drive_publishers"]
                    or "bridge" not in endpoints["drive_subscribers"]
                    or endpoints["pf_publishers"] != ["particle_filter"]
                    or endpoints["odom_publishers"] != ["frenet_odom_republisher"]):
                raise RuntimeError(f"Cannot start: collision={observer.contact}, endpoints={endpoints}")

        check_start()
        print("\nREADY. Confirm RViz and the results window are visible, then press Enter to drive.")
        while not select.select([sys.stdin], [], [], 0)[0]:
            no_launch_failures()
            rclpy.spin_once(observer, timeout_sec=0.1)
        if not sys.stdin.readline():
            return
        check_start()
        origin = odom["latest"]
        if origin is None:
            raise RuntimeError("Simulator odometry is unavailable")
        controller = CollisionStopController()
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(observer)
        executor.add_node(controller)
        finished = False
        verified = False
        end_reason = None
        ended_at = None
        started = time.monotonic()
        print("Driving. Ctrl+C closes the session.")
        last_check = time.monotonic()
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            no_launch_failures()
            now = time.monotonic()
            if timed_run and end_reason is None:
                if observer.finish is not None:
                    end_reason, ended_at = observer.finish, observer.end_time
                elif controller.collision_kind or observer.contact in ("wall", "obstacle"):
                    kind = controller.collision_kind or observer.contact
                    end_reason, ended_at = f"collision_{kind}", now
                elif observer.start is not None and now >= observer.start + 180:
                    end_reason, ended_at = "time_limit", observer.start + 180
                if end_reason is not None:
                    finished = controller.stopped = True
                    controller.control()
                    print(f"Run ended ({end_reason}). RViz and results stay open. Ctrl+C closes the session.")
            if end_reason is not None and not (evidence / "result.json").is_file():
                score = latest_score(evidence)
                score_ready = score is not None and (
                    (end_reason.startswith("collision_") and bool(score["collision_events"]))
                    or (end_reason == "lap_limit" and score["laps_completed"] >= 10)
                    or end_reason == "time_limit"
                )
                if score_ready:
                    clean = []
                    events = score["collision_events"]
                    first_hit = events[0]["lap"] if events else None
                    for lap in score["laps"]:
                        if lap["partial"] or lap["total"] or (first_hit is not None and lap["lap"] > first_hit):
                            break
                        clean.append(float(lap["time"]))
                    result = {
                        "map": "berlin", "obstacles": obstacles, "seed": 2026, "pose_source": "pf",
                        "controller": "berlin_graph", "end": end_reason,
                        "speed_cap_mps": controller.cfg.speed_cap,
                        "consecutive_clean_laps": len(clean), "best_clean_lap_s": min(clean, default=None),
                        "mean_clean_lap_s": round(sum(clean) / len(clean), 3) if clean else None,
                        "timed_laps_total_s": round(sum(clean), 3) if len(clean) == 10 else None,
                        "elapsed_s": round(ended_at - observer.start, 3) if observer.start is not None else None,
                        "official_scorer_json": score_path.name,
                    }
                    pending = evidence / "result.json.tmp"
                    pending.write_text(json.dumps(result, indent=2) + "\n")
                    pending.replace(evidence / "result.json")
                    print("RUN RESULT " + json.dumps(result))
            if not finished and (controller.stopped or observer.contact in ("wall", "obstacle")):
                finished = controller.stopped = True
                print("Collision recorded. RViz and results stay open. Ctrl+C closes the session.")
            if not verified and observer.start is not None and odom["latest"] is not None:
                displacement = sum((a - b) ** 2 for a, b in zip(origin, odom["latest"])) ** 0.5
                if displacement >= 0.25:
                    endpoints = observer.endpoints()
                    if endpoints["drive_publishers"] == ["berlin_graph"] and endpoints["pf_publishers"] == ["particle_filter"]:
                        proof = dict(endpoints=endpoints, displacement_m=displacement, obstacle_count=len(observer.layout))
                        (evidence / "drive-verified.json").write_text(json.dumps(proof, indent=2))
                        print(f"DRIVE VERIFIED: PF and graph active, simulator moved {displacement:.2f} m.")
                        verified = True
            if not verified and not finished and time.monotonic() - started > 35:
                finished = controller.stopped = True
                print("No verified movement after 35 s. Holding zero speed and keeping windows open.")
            if not finished and time.monotonic() - last_check >= 1:
                last_check = time.monotonic()
                endpoints = observer.endpoints()
                if (endpoints["drive_publishers"] != ["berlin_graph"]
                        or endpoints["pf_publishers"] != ["particle_filter"]):
                    controller.stopped = True
                    raise RuntimeError(f"Unexpected ROS endpoints: {endpoints}")
    except KeyboardInterrupt:
        pass
    finally:
        if controller is not None:
            controller.destroy_node()
        for child in reversed(list(children.values())):
            stop(child)
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
