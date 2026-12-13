#!/bin/bash
# 실험 1회 실행 (컨테이너 안에서): 시뮬 + svg_mppi + race_manager + 기록/복구 -> DUR 초 후 종료 -> 전광판 PNG
#
# 사용 (컨테이너 터미널, misys@):
#   bash ~/shared_dir/exp_tools/tools/run_exp.sh <tag> [key=value ...]
# key:
#   dur=120            주행 시간 [s] (svg_mppi 가 /drive 를 내기 시작한 뒤부터)
#   params=<yaml>      svg_mppi 파라미터 파일 (기본: 패키지 svg_mppi_light.yaml)
#   mode=biased_mppi   biased_mppi | mpcc ([12/11] MPCC: berlin_sim_launch(EKF 끔, 명령·IMU odom) + berlin_mpcc_launch. pose=pf 만,
#                      출발 위치는 berlin_start(sim.yaml) 가 정함. 노이즈는 MPCC 입력 토픽으로 연결: IMU -> imu_topic/BERLIN_IMU_TOPIC,
#                      라이다 -> BERLIN_SCAN_TOPIC. odom 노이즈(vnoise/vscale)는 MPCC 가 시뮬 odom 을 안 써서 영향 없음)
#   mspeed=8.0         mode=mpcc 의 최고 속도 [m/s] (berlin_mpcc_launch speed)
#   stall=0            [12/11] eval=1 에서 이 시간[s] 동안 0.10 m 도 못 움직이면 "정지"로 끝냄 (0 = 끔, 출발 후 10 s 부터)
#   obs=0 seed=2026    race_manager 장애물 수 / seed
#   gui=0              1이면 RViz + 전광판 창을 띄움 (WSLg)
#   recover=1          충돌/정지 시 자동 복구
#   set="a:=1 b:=2"    시작 후 ros2 param set /biased_mppi 로 바꿀 값 (공백 구분, 이름:=값)
#   sched=<yaml>       param_scheduler.py 표 (구간/장애물별 파라미터 자동 변경)
#   debug=1            조향이 뒤집히는 순간 solver 상태를 OUT/flip_*.json 으로 저장
#   dbgp=0.1 dbgn=100  (debug=1 과 같이) 뒤집힘과 상관없이 0.1 s 마다 저장, 샘플 궤적 100개
#   eval=1             최종 평가 방식: 자동 복구 없음, 첫 충돌(차가 멈춤) / maxlaps 바퀴 / dur 초 중 먼저 오는 것에서 종료
#   maxlaps=10         eval=1 일 때 이 바퀴 수를 채우면 종료 (평가: 최대 10바퀴 또는 3분)
#   pose=pf            차량 위치 소스: pf(particle filter, 기본, 최종 평가와 같음) | gt(시뮬 정답, 11/20 이전 결과와 비교할 때). pf면 시작 때 /initialpose 로 측위 초기화
#   odom=model         속도 입력: model(기본, GT 없음: EKF 끄고 model_odom.py = 우리 /drive 명령 + 시뮬 속도 제어 모델
#                      + IMU 각속도. 최종 평가는 odom_GT 사용 금지) | gt(기본 스택 EKF = /car_state/odom_GT 속도 + IMU, 비교용).
#                      mode=mpcc 는 기본 gt (MPCC 는 EKF 를 쓰지 않음)
#   init_source=gt     PF 초기 자세 출처: gt(실험 기본값) | map(데모: init_x, init_y[m], init_yaw[rad] 필요)
#   race_first=1       1: race_manager 를 먼저 켜고 첫 장애물 배치가 끝난 뒤 svg_mppi 를 켬 (race_manager 가 장애물 후보 계산에 ~3 s 걸려
#                      그동안 차가 달리면 첫 장애물이 차 위에 생기는 문제 회피). 0: 예전 순서 (svg_mppi 먼저)
#   [장애물 노이즈] onoise=0.10 위치 σ[m]  orot=1 회전 무작위  odyn=0.02 매초 추가로 흔듦[m]  nseed=0
#   [라이다 노이즈] snoise=0.03 거리 σ[m]  sdrop=0.02 빔 누락 확률  sghost=0.005 허상 점 확률 (컨트롤러만 봄)
#   [IMU/odom 노이즈] vnoise=0.05 odom 속도 σ[m/s]  vscale=0.03 속도 스케일 오차  gnoise=0.02 각속도 σ[rad/s]  gbias=0.01 각속도 바이어스[rad/s]
#                     ynoise=0.01 IMU 방향 σ[rad]  ydrift=0.002 IMU 방향 드리프트[rad/s]  (EKF 입력에 섞음: odom_imu_noise.py, nseed 공유)
# 결과: ~/shared_dir/exp_tools/runs/<날짜_시간>_<tag>/  (race_result_*.json/png, trace.csv, events.csv, *.log)

TAG=${1:-run}; shift
dur=120; params=""; mode=biased_mppi; obs=0; seed=2026; gui=0; recover=1; set=""; sched=""; debug=0; dbgp=0; dbgn=400
onoise=0; orot=0; odyn=0; nseed=0; snoise=0; sdrop=0; sghost=0; pose=pf; odom=; eval=0; maxlaps=10; race_first=1
vnoise=0; vscale=0; gnoise=0; gbias=0; ynoise=0; ydrift=0
init_source=gt; init_x=""; init_y=""; init_yaw=""; mspeed=8.0; stall=0
for kv in "$@"; do printf -v "${kv%%=*}" '%s' "${kv#*=}"; done   # key=value (값에 공백이 있어도 됨)
[ "$eval" = 1 ] && recover=0   # 평가 방식: 충돌하면 그 run 은 끝 (사람이 옮기지 않음)
[ "$mode" = biased_mppi ] || [ "$mode" = mpcc ] || { echo "mode must be biased_mppi or mpcc" >&2; exit 2; }
if [ "$mode" = mpcc ]; then
  [ "$pose" = pf ] || { echo "mode=mpcc 는 pose=pf 만 지원합니다 (MPCC 는 파티클 필터 위치를 씀)" >&2; exit 2; }
  [ "$init_source" = gt ] || { echo "mode=mpcc: 출발 위치는 berlin_start(sim.yaml) 가 정하므로 init_source 는 쓰지 않습니다" >&2; exit 2; }
  recover=0  # MPCC 실행은 자동 복구(/initialpose 로 옮기기) 없이
fi

if [ "$init_source" != gt ] && [ "$init_source" != map ]; then
  echo "init_source must be gt or map" >&2
  exit 2
fi
if [ "$init_source" = map ]; then
  if [ "$pose" != pf ]; then
    echo "init_source=map requires pose=pf" >&2
    exit 2
  fi
  init_script="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/init_pf_pose.py"
  init_args=(--source map "--x=$init_x" "--y=$init_y" "--yaw=$init_yaw")
  python3 "$init_script" "${init_args[@]}" --validate-only || exit 2
  recover=0  # 데모 중 기록 노드가 /initialpose 로 자동 복구하는 것을 막음
fi

source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
[ "$mode" = biased_mppi ] && [ -z "$params" ] && params=$(ros2 pkg prefix biased_mppi)/share/biased_mppi/config/biased_mppi.yaml  # [12/10] svg_mppi removed
EXP=~/shared_dir/exp_tools
OUT=$EXP/runs/$(date +%Y%m%d_%H%M%S)_$TAG
mkdir -p "$OUT"
WPNTS=~/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json
[ -z "$odom" ] && { [ "$mode" = mpcc ] && odom=gt || odom=model; }
echo "tag=$TAG dur=$dur params=$params mode=$mode mspeed=$mspeed stall=$stall obs=$obs seed=$seed gui=$gui recover=$recover set=$set sched=$sched debug=$debug dbgp=$dbgp onoise=$onoise orot=$orot odyn=$odyn nseed=$nseed snoise=$snoise sdrop=$sdrop sghost=$sghost vnoise=$vnoise vscale=$vscale gnoise=$gnoise gbias=$gbias ynoise=$ynoise ydrift=$ydrift pose=$pose odom=$odom race_first=$race_first eval=$eval maxlaps=$maxlaps" | tee "$OUT/config.txt"
if [ "$init_source" = map ]; then
  printf 'init_source=map init_x=%s init_y=%s init_yaw=%s\n' "$init_x" "$init_y" "$init_yaw" >> "$OUT/config.txt"
fi
[ -n "$params" ] && cp "$params" "$OUT/params.yaml"
if [ "$debug" = 1 ]; then printf '    debug:\n      dump_dir: "%s"\n      period: %s\n      num_candidates: %s\n' "$OUT" "$dbgp" "$dbgn" >> "$OUT/params.yaml"; fi
# [진단 12/09] EXP_GUIDE_DUMP=1: guide 가 본 장애물 점·고른 경로를 OUT/guide_*.json 으로 저장 (debug.guide_dump_dir)
if [ "${EXP_GUIDE_DUMP:-0}" = 1 ]; then
  if [ "$debug" = 1 ]; then printf '      guide_dump_dir: "%s"\n' "$OUT" >> "$OUT/params.yaml"
  else printf '    debug:\n      guide_dump_dir: "%s"\n' "$OUT" >> "$OUT/params.yaml"; fi
fi
[ -n "$sched" ] && cp "$sched" "$OUT/schedule.yaml"
nz() { python3 -c "import sys; sys.exit(0 if float('$1') != 0 else 1)"; }
SCAN_NOISE=0; OBS_NOISE=0; ODOM_NOISE=0
{ nz $snoise || nz $sdrop || nz $sghost; } && SCAN_NOISE=1
{ nz $onoise || nz $orot || nz $odyn; } && OBS_NOISE=1
{ nz $vnoise || nz $vscale || nz $gnoise || nz $gbias || nz $ynoise || nz $ydrift; } && ODOM_NOISE=1
# mode=mpcc: MPCC 와 그 odom 노드가 읽는 토픽 (노이즈가 켜지면 노이즈 토픽)
IMU_T=/vesc/sensors/imu/raw; [ $ODOM_NOISE = 1 ] && IMU_T=/vesc/sensors/imu/raw_noisy
SCAN_T=/scan; [ $SCAN_NOISE = 1 ] && SCAN_T=/scan_noisy
[ "$mode" = mpcc ] && echo "mpcc: imu=$IMU_T scan=$SCAN_T 출발대기=${BERLIN_START_SETTLE:-1.5(기본)} s 모든쌍검사=${BERLIN_WEAVE_ALL_PAIRS:-1(기본)} 장애물여유=${BERLIN_OBS_MARGIN:-0.06(기본)} 여유가중치=${BERLIN_ROOM_WEIGHT:-1.0(기본)} (odom 노이즈 vnoise/vscale 는 MPCC 에 영향 없음)" >> "$OUT/config.txt"
if [ $SCAN_NOISE = 1 ] && [ "$mode" = biased_mppi ]; then  # controller sees /scan_noisy, the simulator keeps the true scan
  sed -i 's#^\(\s*scan_topic:\s*\)/scan\b#\1/scan_noisy#' "$OUT/params.yaml"
  grep -q "scan_topic: /scan_noisy" "$OUT/params.yaml" || { echo "could not switch scan_topic"; exit 1; }
fi

cleanup() {
  for p in $PIDS; do kill -INT -- -$p 2>/dev/null; done
  sleep 4
  for p in $PIDS; do kill -TERM -- -$p 2>/dev/null; done
  sleep 2
  for p in $PIDS; do kill -KILL -- -$p 2>/dev/null; done
  pkill -f rviz2 2>/dev/null; pkill -f "race_manager" 2>/dev/null; pkill -f exp_monitor.py 2>/dev/null; pkill -f param_scheduler.py 2>/dev/null
  pkill -f obstacle_noise.py 2>/dev/null; pkill -f scan_noise.py 2>/dev/null; pkill -f odom_imu_noise.py 2>/dev/null; pkill -f model_odom.py 2>/dev/null
}
trap cleanup EXIT
PIDS=""
start() {  # start <name> <cmd...> : new process group so it can be stopped as a whole
  local name=$1; shift
  setsid "$@" > "$OUT/$name.log" 2>&1 &
  PIDS="$PIDS $!"
}

# 이전 실행 잔여 프로세스 정리
pkill -f "ros2 launch" 2>/dev/null; pkill -f rviz2 2>/dev/null; pkill -f gym_bridge 2>/dev/null; pkill -f svg_mppi_node 2>/dev/null; pkill -f biased_mppi_node 2>/dev/null
pkill -f exp_monitor.py 2>/dev/null; pkill -f race_manager 2>/dev/null; pkill -f param_scheduler.py 2>/dev/null
pkill -f obstacle_noise.py 2>/dev/null; pkill -f scan_noise.py 2>/dev/null; pkill -f odom_imu_noise.py 2>/dev/null
pkill -f "lib/robot_localization/ekf_node" 2>/dev/null
pkill -f mpcc_node.py 2>/dev/null; pkill -f berlin_model_odom 2>/dev/null; pkill -f berlin_start 2>/dev/null; sleep 2

[ "$pose" = gt ] || [ "$pose" = pf ] || { echo "pose must be gt or pf"; exit 1; }
if [ "$mode" = mpcc ]; then
  start base ros2 launch stack_master berlin_sim_launch.xml imu_topic:=$IMU_T   # base_system(pf, EKF 끔) + 명령·IMU odom + berlin_start
else
  start base ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=$pose
fi
if [ "$gui" != "1" ]; then
  for i in $(seq 1 20); do pgrep -f "rviz2/rviz2" >/dev/null && break; sleep 0.5; done
  sleep 1; pkill -f "rviz2/rviz2"   # GUI 없이: RViz만 끔 (나머지 노드는 그대로)
fi
# 시뮬 준비 대기
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q /global_waypoints_scaled && break; sleep 1; done
sleep 3
if [ $ODOM_NOISE = 1 ] && [ "$mode" = mpcc ]; then
  # MPCC: EKF 없음. 노이즈 노드가 /vesc/sensors/imu/raw_noisy 를 내고, berlin_model_odom(imu_topic)·MPCC(BERLIN_IMU_TOPIC)가 그것을 읽음
  start odomnoise python3 $EXP/tools/odom_imu_noise.py --ros-args -p vsig:=$vnoise -p vscale:=$vscale -p gsig:=$gnoise \
    -p gbias:=$gbias -p ysig:=$ynoise -p ydrift:=$ydrift -p seed:=$nseed
  sleep 2
elif [ "$odom" = model ]; then
  # GT 없는 속도: 스택의 EKF(odom_GT 입력)를 끄고 model_odom.py 가 /early_fusion/odom 을 냄. 노이즈가 있으면 IMU 만 노이즈 토픽
  [ $ODOM_NOISE = 1 ] && start odomnoise python3 $EXP/tools/odom_imu_noise.py --ros-args -p vsig:=$vnoise -p vscale:=$vscale -p gsig:=$gnoise \
    -p gbias:=$gbias -p ysig:=$ynoise -p ydrift:=$ydrift -p seed:=$nseed
  pkill -f "lib/robot_localization/ekf_node"; sleep 1
  start modelodom python3 $EXP/tools/model_odom.py --ros-args -p imu_topic:=$IMU_T -p debug_csv:=$OUT/modelodom.csv
  sleep 2
  pgrep -f "lib/robot_localization/ekf_node" >/dev/null && { echo "ERROR: EKF still running with odom=model"; exit 1; }
  pgrep -f "model_odom[.]py" >/dev/null || { echo "ERROR: model_odom did not start (see $OUT/modelodom.log)"; exit 1; }
elif [ $ODOM_NOISE = 1 ]; then
  # IMU/odom 노이즈: 스택의 EKF 를 끄고, 입력 토픽만 노이즈 토픽으로 바꾼 같은 EKF(ekf_sim.yaml)를 다시 띄운다 (스택 파일은 그대로)
  start odomnoise python3 $EXP/tools/odom_imu_noise.py --ros-args -p vsig:=$vnoise -p vscale:=$vscale -p gsig:=$gnoise \
    -p gbias:=$gbias -p ysig:=$ynoise -p ydrift:=$ydrift -p seed:=$nseed
  EKF_YAML=$(ros2 pkg prefix state_estimation)/share/state_estimation/config/ekf_sim.yaml
  sed -e 's#^\(\s*odom0:\s*\)/car_state/odom_GT\s*$#\1/car_state/odom_noisy#' \
      -e 's#^\(\s*imu0:\s*\)/vesc/sensors/imu/raw\s*$#\1/vesc/sensors/imu/raw_noisy#' "$EKF_YAML" > "$OUT/ekf_noisy.yaml"
  grep -q "odom0: /car_state/odom_noisy" "$OUT/ekf_noisy.yaml" && grep -q "imu0: /vesc/sensors/imu/raw_noisy" "$OUT/ekf_noisy.yaml" \
    || { echo "ERROR: could not switch EKF input topics (see $OUT/ekf_noisy.yaml)"; exit 1; }
  pkill -f "lib/robot_localization/ekf_node"; sleep 1
  start ekf ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file "$OUT/ekf_noisy.yaml" \
    -r /odometry/filtered:=/early_fusion/odom
  sleep 2
  pgrep -f "lib/robot_localization/ekf_node" >/dev/null || { echo "ERROR: noisy EKF did not start (see $OUT/ekf.log)"; exit 1; }
fi
if [ "$mode" = mpcc ]; then  # berlin_sim_launch 의 berlin_start 가 시뮬·PF 를 sim.yaml 출발 자세로 맞춤 -> 끝날 때까지 대기
  for i in $(seq 1 80); do grep -q "berlin_start.*process has finished cleanly" "$OUT/base.log" && break; sleep 0.5; done  # berlin_start 자체 제한 30 s 보다 길게
  grep -q "berlin_start.*process has finished cleanly" "$OUT/base.log" || { echo "ERROR: berlin_start did not finish (see $OUT/base.log)"; exit 1; }
  grep -o "Berlin start pose: .*" "$OUT/base.log" | head -1 >> "$OUT/config.txt"
  sleep 2
elif [ "$pose" = pf ]; then  # 매뉴얼의 2D Pose Estimate 단계: 시작 위치를 particle filter 에 알려줌
  if [ "$init_source" = map ]; then
    if ! timeout 60 python3 "$init_script" "${init_args[@]}" > "$OUT/init_pose.log" 2>&1; then
      echo "Map pose initialization failed; see $OUT/init_pose.log" >&2
      exit 1
    fi
  else
    timeout 60 python3 "$EXP/tools/init_pf_pose.py" > "$OUT/init_pose.log" 2>&1 || echo "warning: init_pf_pose failed, see $OUT/init_pose.log"
  fi
  sleep 3
fi

STOP_ARG=""; [ "$eval" = 1 ] && STOP_ARG="-p stop_file:=$OUT/STOP"   # 빈 값(-p stop_file:=)은 rcl 이 거부해 기록 노드가 죽음
EST_ARG=""; [ "$mode" = mpcc ] && EST_ARG="-p est_topic:=/pf/pose/odom"   # trace 의 est_*/loc_err 를 MPCC 가 쓰는 위치로
start monitor python3 $EXP/tools/exp_monitor.py --ros-args -p out_dir:=$OUT -p waypoints_file:=$WPNTS -p recover:=$([ "$recover" = 1 ] && echo true || echo false) \
  $STOP_ARG $EST_ARG
[ $SCAN_NOISE = 1 ] && start scannoise python3 $EXP/tools/scan_noise.py --ros-args -p sigma:=$snoise -p drop:=$sdrop -p ghost:=$sghost -p seed:=$nseed
start_mppi() {
  if [ "$mode" = mpcc ]; then  # 로그 이름은 다른 도구와 맞춰 mppi.log
    start mppi env BERLIN_IMU_TOPIC=$IMU_T BERLIN_SCAN_TOPIC=$SCAN_T ros2 launch stack_master berlin_mpcc_launch.xml speed:=$mspeed
    for i in $(seq 1 60); do grep -q "LIMITS" "$OUT/mppi.log" && break; sleep 1; done
    grep -q "LIMITS" "$OUT/mppi.log" || echo "warning: MPCC did not report LIMITS in 60 s (see $OUT/mppi.log)"
    return
  fi
  start mppi ros2 launch biased_mppi biased_mppi_launch.xml params:=$OUT/params.yaml
  # MPPI 가 주행을 시작할 때까지 대기
  for i in $(seq 1 60); do grep -q "Biased-MPPI ready" "$OUT/mppi.log" && break; sleep 1; done
  for kv in $set; do ros2 param set /biased_mppi "${kv%%:=*}" "${kv#*:=}" >> "$OUT/param_set.log" 2>&1; done
  [ -n "$sched" ] && start sched python3 $EXP/tools/param_scheduler.py --ros-args -p table:=$OUT/schedule.yaml
}
[ "$race_first" = 1 ] || start_mppi
if [ $OBS_NOISE = 1 ]; then
  # spawner -> /sim/obstacles_raw -> obstacle_noise.py -> /sim/obstacles (simulator); scorer started last (RACE_PID)
  CFG=$(ros2 pkg prefix race_manager)/share/race_manager/config/race_manager_params.yaml
  start onoise python3 $EXP/tools/obstacle_noise.py --ros-args -p pos_sigma:=$onoise -p rot:=$([ "$orot" = 1 ] && echo true || echo false) \
    -p dynamic_sigma:=$odyn -p seed:=$nseed
  start spawner ros2 run race_manager obstacle_spawner --ros-args --params-file $CFG -p waypoints_file:=$WPNTS \
    -p num_obstacles:=$obs -p seed:=$seed -r /sim/obstacles:=/sim/obstacles_raw -r /sim/obstacles/markers:=/sim/obstacles_raw/markers
  start race ros2 run race_manager scorer --ros-args --params-file $CFG -p map_name:=berlin -p waypoints_file:=$WPNTS \
    -p seed:=$seed -p log_dir:=$OUT
  RACE_PID=$!
  for i in $(seq 1 30); do grep -q "new layout" "$OUT/onoise.log" && break; sleep 0.5; done
  grep -q "new layout" "$OUT/onoise.log" || { echo "ERROR: obstacle_noise did not publish obstacles (see $OUT/onoise.log)"; exit 1; }
else
  start race ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=$seed num_obstacles:=$obs \
    log_dir:=$OUT plot:=false   # [12/11] 전광판은 아래 board 가 띄움 (plot 창은 현재 폴더의 ./race_result 를 봄)
  RACE_PID=$!
  if [ "$race_first" = 1 ] && [ "$obs" != 0 ]; then  # 첫 장애물 배치(obstacle_spawner "lap 0 [")가 끝날 때까지 대기
    for i in $(seq 1 60); do grep -q "lap 0 \[" "$OUT/race.log" && break; sleep 0.5; done
    grep -q "lap 0 \[" "$OUT/race.log" || echo "warning: first obstacle layout not seen in 30 s (see $OUT/race.log)"
  fi
fi
# [12/11] 전광판: 이 실행의 기록 파일을 직접 지정해 띄움 (gui=1 일 때만)
[ "$gui" = 1 ] && start board env PYTHONUNBUFFERED=1 bash -c "for i in \$(seq 1 300); do J0=\$(ls -t '$OUT'/race_result_*.json 2>/dev/null | head -1); \
  [ -n \"\$J0\" ] && exec ros2 run race_manager report \"\$J0\" --watch 1; sleep 0.2; done"
[ "$race_first" = 1 ] && start_mppi

echo "running $dur s ... ($OUT)"
# eval=1: 첫 충돌(monitor 가 STOP 파일을 만듦) 또는 maxlaps 바퀴 완주 시 일찍 끝냄
t_end=$(( $(date +%s) + dur ))
while [ $(date +%s) -lt $t_end ]; do
  sleep 1
  [ "$eval" = 1 ] || continue
  if [ -f "$OUT/STOP" ]; then echo "stopped: $(cat "$OUT/STOP")"; sleep 2; break; fi
  if [ "$stall" != 0 ] && [ -f "$OUT/trace.csv" ] && python3 "$EXP/tools/stall_check.py" "$OUT/trace.csv" "$stall" > "$OUT/.stall" 2>/dev/null \
     && mv "$OUT/.stall" "$OUT/STALL"; then
    echo "stopped: $(cat "$OUT/STALL")"; break
  fi
  J=$(ls -t "$OUT"/race_result_*.json 2>/dev/null | head -1)
  if [ -n "$J" ] && python3 -c "import json,sys; sys.exit(0 if json.load(open('$J'))['laps_completed'] >= $maxlaps else 1)" 2>/dev/null; then
    echo "stopped: $maxlaps laps done"; sleep 1; break
  fi
done

# race_manager 를 먼저 Ctrl-C 로 끝내 요약을 남긴다
kill -INT -- -$RACE_PID 2>/dev/null; sleep 3
cleanup; trap - EXIT

J=$(ls -t "$OUT"/race_result_*.json 2>/dev/null | head -1)
if [ -n "$J" ]; then
  ros2 run race_manager report --no-show "$J" > "$OUT/report.log" 2>&1
  python3 - "$J" <<'EOF'
import json, sys
r = json.load(open(sys.argv[1]))
laps = r["laps"]
print("laps=%d best=%s total_hits=%d (obs %d, wall %d) teleports=%d" % (
    r["laps_completed"], r["best_lap"], r["collisions"]["total"], r["collisions"]["obstacle"],
    r["collisions"]["wall"], len(r.get("teleports", []))))
print("lap times:", " ".join("%.2f%s" % (l["time"], "*" if l["total"] or l["partial"] else "") for l in laps))
EOF
fi
if [ "$mode" = mpcc ]; then
  python3 - "$OUT/mppi.log" <<'EOF'
import sys
plan = []
for l in open(sys.argv[1], errors="replace"):
    f = l.split("] ", 1)[-1].split()
    if len(f) == 10 and f[0] == "PLAN":
        plan.append(f)
if plan:
    ms = sorted(float(p[6]) * 1e3 for p in plan)
    q = lambda x: ms[min(len(ms) - 1, int(x * len(ms)))]
    print("mpcc solve ms: median %.1f p95 %.1f max %.0f, fails %d/%d" % (q(0.5), q(0.95), ms[-1], sum(p[7] == "-1.0" for p in plan), len(plan)))
EOF
else
  grep -c "control loop" "$OUT/mppi.log" | xargs echo "overrun warnings:"
fi
echo "OUT=$OUT"
