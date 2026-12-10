#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
workspace=$(dirname "$PWD")
run_dir="${BERLIN_RL_RUN:-$workspace/berlin-rl-runs/main}"
device="${BERLIN_RL_DEVICE:-cpu}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$workspace/berlin-rl-deps${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$device" == cuda ]]; then
    export PYTHONPATH="$workspace/berlin-rl-cuda:$PYTHONPATH"
fi
case "${1:-status}" in
    status) cat "$run_dir/status.json" ;;
    logs) exec tail -f "$run_dir/learner.log" ;;
    tensorboard) exec python3 -m tensorboard.main --logdir "$run_dir/tensorboard" --host 127.0.0.1 ;;
    stop)
        read -r pid start < "$run_dir/learner.pid"
        if [[ $(awk '$3 !~ /^[ZX]$/ {print $22}' "/proc/$pid/stat" 2>/dev/null) == "$start" ]] &&
           tr '\0' ' ' < "/proc/$pid/cmdline" | grep -q 'berlin_rl/learner.py'; then
            kill -TERM "$pid"
        else
            echo "No matching learner process"
            exit 1
        fi
        ;;
    start|resume|evaluate|deploy)
        source /opt/ros/humble/setup.bash
        source install/setup.bash
        if [[ $1 == evaluate ]]; then
            selection=$(python3 - "$run_dir" <<'PY'
import json
from pathlib import Path
import sys
root = Path(sys.argv[1])
if (root / "best-long.zip").is_file():
    metadata = json.loads((root / "best-long-actor/manifest.json").read_text())
    print(root / "best-long.zip", metadata["speed_limit"])
else:
    metadata = json.loads((root / "best.json").read_text())
    print(metadata["path"], metadata["speed_limit"])
PY
)
            read -r model limit <<< "$selection"
            export ROS_DOMAIN_ID=74
            exec python3 -u berlin_rl/learner.py --directory "$run_dir/final-test" \
                 --device "$device" --eval "$model" --eval-limit "$limit"
        fi
        if [[ $1 == deploy ]]; then
            exec python3 -u berlin_rl/deploy.py "$2"
        fi
        mkdir -p "$run_dir"
        if [[ -f "$run_dir/learner.pid" ]]; then
            read -r existing existing_start < "$run_dir/learner.pid"
            if [[ $(awk '$3 !~ /^[ZX]$/ {print $22}' "/proc/$existing/stat" 2>/dev/null) == "$existing_start" ]]; then
                echo "Learner already running as PID $existing"
                exit 1
            fi
        fi
        if [[ $1 == resume && ! -f "$run_dir/latest.json" ]]; then
            echo "No checkpoint for $run_dir"
            exit 1
        fi
        export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}"
        nohup setsid python3 -u berlin_rl/learner.py --directory "$run_dir" --device "$device" \
            >> "$run_dir/learner.log" 2>&1 </dev/null &
        pid=$!
        sleep .15
        start=$(awk '$3 !~ /^[ZX]$/ {print $22}' "/proc/$pid/stat")
        printf '%s %s\n' "$pid" "$start" > "$run_dir/learner.pid"
        echo "Started detached SAC learner PID $pid in $run_dir"
        ;;
    *) echo "Usage: $0 {start|resume|status|logs|tensorboard|stop|evaluate|deploy}"; exit 2 ;;
esac
