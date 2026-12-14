#!/bin/bash
# run_demo.sh — 8조 최종 레이스 스택을 터미널 하나에서 한 번에 실행한다 (misys:final_demo 컨테이너 안).
#   bash ~/final_demo/run_demo.sh <장애물 수 0|1|3|5> [seed, 기본 2026]
# 순서
#   1) 레이스 스택: F1Tenth Gym 시뮬레이터 + RViz + 파티클 필터 (stack_master berlin_sim_launch.xml = base_system_launch.xml pose_source:=pf use_ekf:=false)
#      EKF(/car_state/odom_GT 속도를 씀)는 띄우지 않고 berlin_model_odom(주행 명령 + IMU)이 /early_fusion/odom 을 냄
#   2) 파티클 필터 초기 위치 = 공식 출발 자세 (berlin_start: 설치된 sim.yaml 의 sx, sy, stheta). GT 는 쓰지 않는다
#   3) race_manager: 장애물 배치, 랩 기록판
#   4) Biased-MPPI 주행 노드
# 끝내기: 이 터미널에서 Ctrl+C (모두 종료). 로그와 결과: ~/final_demo/logs/<시각>_o<장애물>_s<seed>/
# 실행 순서와 PF 초기화 재시도는 이해담의 prepare-b46-run.sh(WSL에서 docker exec 로 실행)를 컨테이너 안에서 쓰도록 옮긴 것.
# [담당] 지민혁 작성. 함수마다 아래 주석 (start_base 의 GT 없는 스택 시작 부분은 국소이, 4e5aea6)
set -o pipefail
obs=${1:-}; seed=${2:-2026}
if [[ ! $obs =~ ^(0|1|3|5)$ || ! $seed =~ ^[0-9]+$ ]]; then
  echo "사용법: bash $0 <장애물 수 0|1|3|5> [seed]"; exit 2
fi
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=${WS:-$HOME/forza_ws/race_stack}
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
LOG=$HERE/logs/$(date +%Y%m%d_%H%M%S)_o${obs}_s${seed}
mkdir -p "$LOG"

# 이전 실행이 남아 있으면 정리
pat='ros2 launch (stack_master (base_system|berlin_sim)_launch.xml|biased_mppi biased_mppi_launch.xml|race_manager race_manager_launch.xml)'
if pgrep -f "$pat" >/dev/null; then
  echo "이전 실행을 끕니다..."
  pkill -INT -f "$pat"
  for i in $(seq 30); do pgrep -f "$pat" >/dev/null || break; sleep 0.3; done
  pkill -KILL -f "$pat" 2>/dev/null; sleep 1
fi

PGIDS=()
# start 함수는 지민혁 담당
start() {  # start <로그 이름> <명령...> : 새 프로세스 그룹으로 띄워 한꺼번에 끌 수 있게
  local name=$1; shift
  env --default-signal=INT,QUIT setsid "$@" </dev/null >"$LOG/$name.log" 2>&1 &
  PGIDS+=($!)
}
# stop_all 함수는 지민혁 담당
stop_all() {
  trap - INT TERM EXIT
  echo; echo "종료 중..."
  for p in "${PGIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 3
  for p in "${PGIDS[@]}"; do kill -TERM -- -"$p" 2>/dev/null; done; sleep 1
  for p in "${PGIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  echo "로그와 결과: $LOG"
}
trap stop_all INT TERM EXIT

# start_base 함수는 지민혁 담당 (처음 작성), 지금의 GT 없는 스택 시작·berlin_start 대기·EKF / berlin_model_odom 확인 부분은 국소이 담당 (4e5aea6)
start_base() {
  echo "[1/4] 레이스 스택 시작 (시뮬레이터, RViz, 파티클 필터, GT 없는 오도메트리)..."
  start base ros2 launch stack_master berlin_sim_launch.xml
  # berlin_start: 시뮬레이터와 파티클 필터를 공식 출발 자세(sim.yaml)로 맞추고 끝남 (자체 제한 30 s)
  for i in $(seq 100); do grep -q "berlin_start.*process has finished cleanly" "$LOG/base.log" 2>/dev/null && break; sleep 0.5; done
  grep -q "berlin_start.*process has finished cleanly" "$LOG/base.log" || return 1
  pgrep -f "lib/robot_localization/ekf_node" >/dev/null && { echo "      EKF 가 떠 있음 (GT 속도 사용): race_stack_changes 가 설치되지 않음"; return 1; }
  pgrep -f "berlin_model_odom" >/dev/null || { echo "      berlin_model_odom 이 뜨지 않음"; return 1; }
  echo "[2/4] 파티클 필터 초기 위치 = 공식 출발 자세 ($(grep -o 'Berlin start pose: .*' "$LOG/base.log" | head -1))"
}
if ! start_base; then
  echo "      파티클 필터 초기화가 끝나지 않아 레이스 스택을 한 번 다시 띄웁니다"
  kill -INT -- -"${PGIDS[-1]}" 2>/dev/null; sleep 4; kill -KILL -- -"${PGIDS[-1]}" 2>/dev/null; sleep 1
  start_base || { echo "레이스 스택 시작 실패. 로그: $LOG/base.log"; exit 1; }
fi

echo "[3/4] race_manager 시작 (장애물 $obs 개, seed $seed)"
# 기록판(report)은 현재 폴더의 race_result/ 를 따라가므로 로그 폴더에서 띄운다
pushd "$LOG" >/dev/null
start race ros2 launch race_manager race_manager_launch.xml map_name:=berlin num_obstacles:="$obs" seed:="$seed"
popd >/dev/null
for i in $(seq 100); do grep -qE 'lap 0 \[.*\]: [0-9]+ obstacles' "$LOG/race.log" 2>/dev/null && break; sleep 0.2; done

echo "[4/4] Biased-MPPI 주행 시작"
start mppi ros2 launch biased_mppi biased_mppi_launch.xml
echo
echo "주행 중입니다. 랩 기록은 race_manager 기록판 창에 나옵니다. 끝내려면 이 터미널에서 Ctrl+C"
echo "충돌 후 다시 출발하려면: RViz 의 '2D Pose Estimate' 로 충돌 지점보다 3 m 이상 뒤, 진행 방향으로 차를 놓습니다"
wait
