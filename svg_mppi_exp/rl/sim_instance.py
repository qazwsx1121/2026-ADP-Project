#!/usr/bin/env python3
"""[1208_v2] 학습 전용 시뮬레이션 인스턴스 실행기.

평가용 run_exp.sh 는 건드리지 않는다. run_exp.sh 와 다른 점:
  - ROS_DOMAIN_ID 로 인스턴스를 분리한다 (같은 PC 에서 여러 개 동시 실행).
  - 시작할 때 다른 ROS 프로세스를 pkill 하지 않는다. 끝낼 때도 자기가 만든 프로세스 그룹만 끈다.
  - RViz 는 자기 프로세스 그룹 안의 rviz2 만 PID 로 끈다 (gym_bridge_launch.py 가 항상 띄움, 수정 금지 파일).
  - (선택) taskset 으로 CPU 코어를 나눠 준다.
F1Tenth Gym, race_manager, 제공 launch 파일은 그대로 실행한다 (수정 없음).

주의: 이 인스턴스가 도는 동안 run_exp.sh 를 실행하면 run_exp.sh 의 pkill 이 이 인스턴스도 끈다.
"""
import os
import signal
import subprocess
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
EXP = os.path.join(REPO, "svg_mppi_exp")
WS = os.path.expanduser("~/forza_ws/race_stack")
WPNTS = os.path.join(WS, "stack_master/maps/berlin/global_waypoints.json")
START = (0.5, 1.25, -0.7)  # stack_master/config/SIM/sim.yaml sx, sy, stheta (평가 출발 자세, init_source=map)
SOURCE = "source /opt/ros/humble/setup.bash && source {ws}/install/setup.bash && exec ".format(ws=WS)


def group_pids(pgid):
    out = []
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open(f"/proc/{d}/stat") as f:
                st = f.read()
            if int(st[st.rfind(")") + 2:].split()[2]) == pgid:
                out.append(int(d))
        except (OSError, ValueError, IndexError):
            pass
    return out


def cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        return ""


def cpu_ticks(pids):
    t = 0
    for p in pids:
        try:
            with open(f"/proc/{p}/stat") as f:
                st = f.read()
            fs = st[st.rfind(")") + 2:].split()
            t += int(fs[11]) + int(fs[12])  # utime + stime
        except (OSError, ValueError, IndexError):
            pass
    return t


class SimInstance:
    """base system + (race_manager) + svg_mppi, all in ROS_DOMAIN_ID = domain."""

    def __init__(self, domain, out_dir, params, cpus=None, log=print):
        self.domain, self.out, self.params, self.cpus, self.log = domain, out_dir, params, cpus, log
        os.makedirs(out_dir, exist_ok=True)
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(domain), PYTHONUNBUFFERED="1")
        self.procs = {}  # name -> Popen (each its own process group)
        self.timeline = {}

    # ---------- process helpers ----------
    def start(self, name, cmd, env_prefix=""):
        pre = env_prefix + (f"taskset -c {self.cpus} " if self.cpus else "")
        logf = open(os.path.join(self.out, f"{name}.log"), "w")
        p = subprocess.Popen(["bash", "-c", SOURCE + pre + cmd], env=self.env, stdout=logf, stderr=subprocess.STDOUT,
                             start_new_session=True)
        self.procs[name] = p
        return p

    def stop(self, name, wait=4.0):
        p = self.procs.pop(name, None)
        if p is None:
            return
        for sig, t in ((signal.SIGINT, wait), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            t0 = time.time()
            while time.time() - t0 < t and group_pids(p.pid):
                time.sleep(0.1)
            if not group_pids(p.pid):
                break
        try:
            p.wait(timeout=1)
        except subprocess.TimeoutExpired:
            pass

    def stop_all(self):
        for name in list(self.procs)[::-1]:
            self.stop(name)

    def pids(self):
        out = []
        for p in self.procs.values():
            out += group_pids(p.pid)
        return out

    def wait_log(self, name, text, timeout):
        path = os.path.join(self.out, f"{name}.log")
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                if text in open(path, errors="replace").read():
                    return True
            except OSError:
                pass
            time.sleep(0.2)
        return False

    def ros(self, args, timeout=20):
        return subprocess.run(["bash", "-c", SOURCE + args], env=self.env, capture_output=True, text=True, timeout=timeout)

    def mark(self, k):
        self.timeline[k] = time.time()

    # ---------- stages ----------
    def start_base(self):
        self.mark("t0")
        p = self.start("base", "ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf")
        # headless: kill only the rviz2 of this process group, by PID
        t0 = time.time()
        while time.time() - t0 < 15:
            rv = [q for q in group_pids(p.pid) if "rviz2/rviz2" in cmdline(q)]
            if rv:
                time.sleep(0.5)
                for q in rv:
                    try:
                        os.kill(q, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                break
            time.sleep(0.2)
        t0 = time.time()
        while time.time() - t0 < 60:
            r = self.ros("ros2 topic list --no-daemon", timeout=20)
            if "/global_waypoints_scaled" in r.stdout:
                break
            time.sleep(0.5)
        else:
            raise RuntimeError(f"domain {self.domain}: no /global_waypoints_scaled")
        self.mark("base_ready")

    def init_pf(self, pose=START):
        x, y, yaw = pose
        r = self.ros(f"python3 {EXP}/tools/init_pf_pose.py --source map --x={x} --y={y} --yaw={yaw}", timeout=60)
        open(os.path.join(self.out, "init_pose.log"), "a").write(r.stdout + r.stderr)
        if r.returncode != 0:
            raise RuntimeError(f"domain {self.domain}: PF init failed (see init_pose.log)")
        self.mark("pf_ready")

    def start_race(self, obs, seed):
        self.start("race", f"ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:={seed} "
                           f"num_obstacles:={obs} log_dir:={self.out} plot:=false")
        if obs > 0 and not self.wait_log("race", "lap 0 [", 30):
            self.log(f"domain {self.domain}: first obstacle layout not seen in 30 s")
        self.mark("race_ready")

    def start_mppi(self, omp_passive=False):
        # omp_passive: OpenMP worker threads sleep instead of spin-waiting between parallel regions (training only;
        # same algorithm and thread count, measured separately for its effect on calc time)
        self.start("mppi", f"ros2 launch svg_mppi svg_mppi_launch.xml mpc_mode:=svg_mppi params:={self.params}",
                   env_prefix="env OMP_WAIT_POLICY=PASSIVE " if omp_passive else "")
        if not self.wait_log("mppi", "SVG-MPPI ready", 60):
            raise RuntimeError(f"domain {self.domain}: svg_mppi did not start")
        self.mark("mppi_ready")

    def start_monitor(self, recover=True):
        self.start("monitor", f"python3 {EXP}/tools/exp_monitor.py --ros-args -p out_dir:={self.out} "
                              f"-p waypoints_file:={WPNTS} -p recover:={'true' if recover else 'false'}")
