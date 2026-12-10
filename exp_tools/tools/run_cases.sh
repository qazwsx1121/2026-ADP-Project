#!/bin/bash
# 정해진 (장애물 수, seed) 경우들을 한 설정으로 차례로 달린다. 두 설정 비교(A/B)는 tag 를 바꿔 두 번 실행.
#
# 사용 (컨테이너):
#   bash run_cases.sh tag=vB                                   # 패키지 기본값(light), 기본 21경우, 노이즈 켬
#   bash run_cases.sh tag=vP13 base=<설정.yaml>                 # 다른 설정 (패키지 light yaml 형식)
#   bash run_cases.sh tag=x cases="3 512|5 512" noise=""       # 경우 지정, 노이즈 끔
# 옵션
#   tag=<이름>     결과 폴더 runs/*_<tag>G_o<장애물>_s<seed>, 기록 runs/cases_<tag>.log
#   base=<yaml>    eval_sweep.sh 의 base (비우면 패키지 svg_mppi_light.yaml)
#   cases="o s|o s|..."  기본: 장애물 1/3/5 x seed 8 31 64 256 512 777 1234 (12/07 검증 세트)
#   noise="..."    run_exp.sh 노이즈 옵션 (기본: 12/07 학습·검증에 쓴 오도메트리·IMU 노이즈)
# 결과 표: python3 analysis/eval_summary.py <tag>G (eval_sweep.sh 가 끝에 출력)
source /opt/ros/humble/setup.bash; source ~/forza_ws/race_stack/install/setup.bash
E=$(cd "$(dirname "$0")/.." && pwd)
tag=cases; base=""
cases=""; for o in 1 3 5; do for s in 8 31 64 256 512 777 1234; do cases="$cases|$o $s"; done; done; cases=${cases#|}
noise="vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002"
for kv in "$@"; do printf -v "${kv%%=*}" '%s' "${kv#*=}"; done
LOG=$E/runs/cases_${tag}.log
echo "[$(date +%H:%M)] start tag=$tag base=${base:-package light} cases=$cases noise=$noise" | tee -a $LOG
IFS='|' read -ra CS <<< "$cases"
for os in "${CS[@]}"; do
  set -- $os; o=$1; s=$2
  bash $E/tools/eval_sweep.sh cfgs=G obs=$o seeds=$s tag=$tag ${base:+base=$base} noise="$noise" 2>&1 \
    | grep -E "stopped:|laps=" | grep -v "params=" | sed "s/^/  $tag o$o s$s /" | tee -a $LOG
done
echo "[$(date +%H:%M)] $tag done" | tee -a $LOG
