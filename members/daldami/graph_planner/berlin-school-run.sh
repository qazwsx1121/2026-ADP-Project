#!/usr/bin/env bash
set -Eeuo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
ctr=${BERLIN_CONTAINER:-forza-school-berlin-gui}
if (( EUID != 0 )); then
    obstacles=${1:-0}
    speed_cap=${2:-}
    [[ $# -le 2 && "$obstacles" =~ ^(0|5)$ && ( -z "$speed_cap" || "$speed_cap" == 7.0 ) ]] || { echo "Usage: bash ~/berlin-school-run.sh [0|5] [7.0]"; exit 2; }
    [[ -t 0 && -n ${DISPLAY:-} ]] || { echo "Run in the Ubuntu desktop terminal with DISPLAY set."; exit 1; }
    out=$(mktemp -d "$HOME/berlin-school-$(date +%Y%m%d-%H%M%S).XXXXXX")
    cookie=$(mktemp)
    trap 'rm -f -- "$cookie"' EXIT
    if command -v xauth >/dev/null; then
        xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
    fi
    echo "Logs: $out"
    sudo bash "$PWD/berlin-school-run.sh" "$HOME" "$out" "$DISPLAY" "$cookie" "$obstacles" "$speed_cap" "$ctr" "${BERLIN_RACE_WS:-}" "${BERLIN_ORIGINAL_MAP_DIR:-}" |& tee "$out/terminal.log"
    exit "${PIPESTATUS[0]}"
fi
school_home=$1
out=$2
display=$3
cookie=$4
obstacles=$5
speed_cap=$6
ctr=$7
race_ws=$8
original_map=$9
remote="/tmp/${out##*/}"
collect() {
    local status=$?
    trap - EXIT
    if [[ -n ${sync_pid:-} ]]; then
        kill "$sync_pid" 2>/dev/null || true
        wait "$sync_pid" 2>/dev/null || true
    fi
    docker exec "$ctr" cat "$remote/map-check.log" > "$out/map-check.log" 2>/dev/null || true
    if docker exec "$ctr" test -d "$remote/evidence"; then
        docker exec "$ctr" tar -C "$remote" -cf - evidence | tar --no-same-owner -xf - -C "$out" || true
    fi
    docker exec "$ctr" bash -c ': > "$1/Xauthority"' _ "$remote" 2>/dev/null || true
    dmesg --color=never 2>/dev/null | awk '/invalid opcode|illegal instruction|trap.*python|trap.*particle/ {print}' > "$out/kernel-pf.log" || true
    if command -v coredumpctl >/dev/null; then
        coredumpctl --no-pager --since "$started" list SIG=4 > "$out/coredumps.log" 2>&1 || true
    fi
    chown -R "$SUDO_UID:$SUDO_GID" "$out"
    echo "Logs: $out"
    exit "$status"
}
started=$(date '+%F %T')
trap collect EXIT
docker inspect --format '{{.Config.Image}} {{.Config.User}} {{json .Mounts}}' "$ctr" > "$out/container.log"
docker start "$ctr"
docker exec "$ctr" mkdir -p "$remote"
python3 - "$out/planner.zip" <<'ZIP'
import sys
from zipfile import ZIP_DEFLATED, ZipFile

with ZipFile(sys.argv[1], "w", ZIP_DEFLATED) as bundle:
    for name in ('ros_node.py', 'graph_planner.py', 'init_pf_pose.py', 'run_evaluation.py', 'simulate.py'):
        bundle.write(name, f"Graph-Planner/{name}")
ZIP
docker cp "$out/planner.zip" "$ctr:$remote/planner.zip"
docker cp berlin-school-session.py "$ctr:$remote/session.py"
docker cp berlin-school-map.py "$ctr:$remote/berlin_school_map.py"
if [[ -n "$original_map" ]]; then
    docker cp "$original_map" "$ctr:$remote/original"
elif [[ -d "$school_home/berlin-course-original" ]]; then
    docker cp "$school_home/berlin-course-original" "$ctr:$remote/original"
fi
map="${race_ws:-/home/misys/forza_ws/race_stack}/stack_master/maps/berlin"
docker exec "$ctr" mkdir -p "$remote/donors"
while read -r donor image; do
    [[ "$donor" != "$ctr" && "$image" == *forza* ]] || continue
    mkdir -p "$out/donor-maps/$donor"
    if docker cp "$donor:$map" "$out/donor-maps/$donor/berlin" >> "$out/container.log" 2>&1; then
        docker cp "$out/donor-maps/$donor" "$ctr:$remote/donors/$donor"
    fi
done < <(docker ps -a --format '{{.Names}} {{.Image}}')
docker exec -i "$ctr" bash -c 'umask 077; cat > "$1/Xauthority"' _ "$remote" < "$cookie"
if [[ "$obstacles" == 5 ]]; then
    (
        until docker exec "$ctr" test -f "$remote/evidence/result.json"; do sleep 2; done
        docker exec "$ctr" tar -C "$remote" -cf - evidence | tar --no-same-owner -xf - -C "$out"
        chown -R "$SUDO_UID:$SUDO_GID" "$out/evidence"
        echo "Race result saved: $out/evidence/result.json"
    ) < /dev/null &
    sync_pid=$!
fi
ros_args=()
if [[ -n "$speed_cap" ]]; then
    ros_args=(--ros-args -p "speed_cap:=$speed_cap")
fi
docker exec -it -e DISPLAY="$display" -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
    -e BERLIN_OBSTACLES="$obstacles" -e BERLIN_RACE_WS="$race_ws" \
    -e XAUTHORITY="$remote/Xauthority" "$ctr" bash -c '
    source /opt/ros/humble/setup.bash || exit
    ws="${BERLIN_RACE_WS:-$HOME/forza_ws/race_stack}"
    if [[ -z "$BERLIN_RACE_WS" && ! -f "$ws/install/setup.bash" ]]; then ws=/home/misys/forza_ws/race_stack; fi
    source "$ws/install/setup.bash" || exit
    ulimit -c unlimited || true
    cd "$1" || exit
    shift
    exec python3 -u -X faulthandler session.py "$@"
' _ "$remote" "${ros_args[@]}"
