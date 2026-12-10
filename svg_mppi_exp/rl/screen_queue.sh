#!/bin/bash
# [1210] 선별 실험 대기열: (평가 배치가 끝난 뒤) svg_mppi 빌드 -> screen.py 를 차례로 실행.
#   bash svg_mppi_exp/rl/screen_queue.sh <기다릴 PID 또는 0> <분> <이름:설정... 줄 파일>
# 줄 형식: 이름 | screen.py 추가 인자   (예: S1_alat6 | --set guide.a_lat=6)
set -u
WAIT_PID=$1; MIN=$2; LIST=$3
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
E="$(cd "$HERE/.." && pwd)"
log() { echo "[$(date +%F' '%T)] $*"; }
if [ "$WAIT_PID" != 0 ]; then
  while kill -0 "$WAIT_PID" 2>/dev/null; do sleep 20; done
  log "pid $WAIT_PID done"
fi
log "build svg_mppi"
( set +u
  source /opt/ros/humble/setup.bash && source ~/forza_ws/race_stack/install/setup.bash && cd ~/forza_ws/race_stack && \
  colcon build --packages-select svg_mppi 2>&1 | tail -2 )
grep -v '^\s*#' "$LIST" | grep '|' | while IFS='|' read -r name extra; do
  name=$(echo $name)
  log "screen $name: $extra"
  bash "$HERE/run.sh" screen.py --name "$name" --params "$E/configs/rl/rl_base_g1.yaml" --minutes "$MIN" $extra \
    > "$E/rl_runs/screen/$name.log" 2>&1 < /dev/null
  log "screen $name done: $(grep -c '^\[screen ' "$E/rl_runs/screen/$name.log") episodes; $(grep '^\[screen ' "$E/rl_runs/screen/$name.log" | tail -1 | sed 's/.*| //')"
done
log "queue done"
