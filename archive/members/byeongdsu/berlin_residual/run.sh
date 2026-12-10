#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
workspace=$(dirname "$PWD")
run_dir="${BERLIN_RESIDUAL_RUN:-$workspace/berlin-residual-runs/main}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID="${BERLIN_RESIDUAL_DOMAIN:-76}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$workspace/berlin-rl-deps${PYTHONPATH:+:$PYTHONPATH}"
case "${1:-status}" in
 status) cat "$run_dir/status.json" ;;
 logs) exec tail -f "$run_dir/learner.log" ;;
 stop)
    pid=$(cat "$run_dir/learner.pid")
    if tr '\0' ' ' < "/proc/$pid/cmdline" | grep -q 'berlin_residual/train.py'; then kill -TERM "$pid"; fi ;;
 start|resume)
    mkdir -p "$run_dir"
    if [[ -f "$run_dir/learner.pid" ]] && ps -p "$(cat "$run_dir/learner.pid")" -o stat= | grep -q '^[^Z]'; then
        echo "Residual learner already active"; exit 1
    fi
    nohup setsid python3 -u berlin_residual/train.py --directory "$run_dir" --device cpu \
        >> "$run_dir/learner.log" 2>&1 </dev/null &
    echo "$!" > "$run_dir/learner.pid"
    ;;
 deploy) exec python3 -u berlin_residual/deploy.py "$2" ;;
 baseline) exec python3 -u berlin_residual/train.py baseline "$run_dir/baseline" 1 3 5 ;;
 evaluate) exec python3 -u berlin_residual/train.py --directory "$run_dir/test" --device cpu \
              --eval "$run_dir/best-residual.zip" --eval-limit 6.2 ;;
 *) exit 2 ;;
esac
