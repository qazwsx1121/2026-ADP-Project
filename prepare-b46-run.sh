#!/usr/bin/env bash
set -euo pipefail

if [[ $# -gt 2 || ! ${1:-} =~ ^(0|1|3|5)$ || ! ${2:-2026} =~ ^[0-9]+$ ]]; then
    echo "Usage: $0 {0|1|3|5} [seed]" >&2
    exit 2
fi

docker exec -i adp-berlin-b46 bash -s -- "$1" "${2:-2026}" <<'CONTAINER'
set -eo pipefail
obstacles=$1
seed=$2
root="$HOME/forza_ws/race_stack"
run_root="$HOME/shared_dir/adp-berlin-runs"
mkdir -p "$run_root"
exec 9>"$run_root/.prepare.lock"
flock -n 9 || { echo "Another run is being prepared." >&2; exit 1; }

source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
cd "$root"

launch_pattern='^([^ ]*/)?python3 ([^ ]*/)?ros2 launch (biased_mppi biased_mppi_launch\.xml|race_manager race_manager_launch\.xml|stack_master base_system_launch\.xml)( |$)'
mapfile -t old_pids < <(pgrep -f "$launch_pattern" || true)
if (( ${#old_pids[@]} )); then
    kill -INT "${old_pids[@]}"
    for attempt in {1..30}; do
        if ! pgrep -f "$launch_pattern" >/dev/null; then break; fi
        sleep 0.3
    done
    if pgrep -af "$launch_pattern"; then
        echo "Previous launches are still exiting. Retry after they stop." >&2
        exit 1
    fi
    sleep 1
fi

run_dir=$(mktemp -d "$run_root/o${obstacles}_seed${seed}_$(date +%Y%m%d-%H%M%S)_XXXXXX")
mkdir "$run_dir/results"
base_pid=
race_pid=
cleanup_on_failure() {
    for pid in "$race_pid" "$base_pid"; do
        if [[ -n $pid ]]; then kill -INT "$pid" 2>/dev/null || true; fi
    done
    echo "Preparation failed. Logs: $run_dir" >&2
}
trap cleanup_on_failure ERR

sim_config="$root/install/stack_master/share/stack_master/config/SIM/sim.yaml"
pose=$(python3 -c '
import sys
import yaml
with open(sys.argv[1]) as stream:
    params = yaml.safe_load(stream)["bridge"]["ros__parameters"]
print(params["sx"], params["sy"], params["stheta"])
' "$sim_config")
read -r x y yaw <<< "$pose"
start_base() {
    env --default-signal=INT,QUIT setsid ros2 launch stack_master base_system_launch.xml \
        map_name:=berlin pose_source:=pf 9>&- </dev/null >>"$run_dir/base.log" 2>&1 &
    base_pid=$!
    timeout 45s ros2 topic echo --once --field header /scan sensor_msgs/msg/LaserScan >/dev/null || return
    python3 "$HOME/shared_dir/exp_tools/tools/init_pf_pose.py" --source map \
        --x="$x" --y="$y" --yaw="$yaw" | tee -a "$run_dir/init-pose.log"
}
if ! start_base; then
    echo "PF initialization did not complete. Restarting the base stack once." >&2
    kill -INT "$base_pid" 2>/dev/null || true
    for attempt in {1..30}; do
        if ! kill -0 "$base_pid" 2>/dev/null; then break; fi
        sleep 0.3
    done
    if kill -0 "$base_pid" 2>/dev/null; then
        echo "Base launch is still exiting. Logs: $run_dir" >&2
        exit 1
    fi
    sleep 1
    start_base
fi

env --default-signal=INT,QUIT setsid ros2 launch race_manager race_manager_launch.xml map_name:=berlin \
    num_obstacles:="$obstacles" seed:="$seed" plot:=false log_dir:="$run_dir/results" \
    9>&- </dev/null >"$run_dir/race.log" 2>&1 &
race_pid=$!
for attempt in {1..100}; do
    if grep -m1 -E 'lap 0 \[.*\]: [0-9]+ obstacles' "$run_dir/race.log"; then break; fi
    kill -0 "$race_pid"
    sleep 0.2
done
grep -qE 'lap 0 \[.*\]: [0-9]+ obstacles' "$run_dir/race.log"
ln -sfn "$run_dir" "$run_root/latest"
trap - ERR
printf 'Run directory: %s\n' "$run_dir"
CONTAINER
