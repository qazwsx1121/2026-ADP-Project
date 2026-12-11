#!/bin/bash
# 정해진 (장애물 수, seed) 경우들을 한 컨트롤러·설정으로 평가 방식(eval=1, 최대 10랩 / 3분, 첫 충돌에서 끝)으로 차례로 달린다.
# 두 설정·두 후보 비교는 tag 를 바꿔 두 번 실행. [12/11] SVG-MPPI 용 eval_sweep.sh 대신 run_exp.sh 를 직접 부름
#
# 사용 (컨테이너):
#   bash run_cases.sh tag=bB mode=biased_mppi                  # Biased-MPPI 패키지 기본 설정, 기본 21경우, 노이즈 켬
#   bash run_cases.sh tag=bX mode=biased_mppi params=<설정.yaml>
#   bash run_cases.sh tag=mB mode=mpcc                         # MPCC (최고 속도 기본 8 m/s, extra="mspeed=7" 로 변경)
#   bash run_cases.sh tag=x mode=mpcc cases="3 512|5 512" noise=""   # 경우 지정, 노이즈 끔
# 옵션
#   tag=<이름>     결과 폴더 runs/*_<tag>_o<장애물>_s<seed>, 기록 runs/cases_<tag>.log
#   mode=biased_mppi | mpcc,  params=<yaml> (biased_mppi 만, 비우면 패키지 기본)
#   cases="o s|o s|..."  기본: 장애물 1/3/5 x seed 8 31 64 256 512 777 1234 (12/07 검증 세트)
#   noise="..."    run_exp.sh 노이즈 옵션 (기본: 12/07 학습·검증에 쓴 오도메트리·IMU 노이즈)
#   gui=1          run_exp.sh gui (RViz + 전광판)
#   extra="..."    run_exp.sh 에 그대로 넘길 옵션 (예: "stall=10 mspeed=7")
# 결과 표: python3 analysis/eval_summary.py <tag> (끝에 출력)
source /opt/ros/humble/setup.bash; source ~/forza_ws/race_stack/install/setup.bash
E=$(cd "$(dirname "$0")/.." && pwd)
tag=cases; mode=biased_mppi; params=""; gui=1; extra=""
cases=""; for o in 1 3 5; do for s in 8 31 64 256 512 777 1234; do cases="$cases|$o $s"; done; done; cases=${cases#|}
noise="vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002"
for kv in "$@"; do printf -v "${kv%%=*}" '%s' "${kv#*=}"; done
LOG=$E/runs/cases_${tag}.log
echo "[$(date +%H:%M)] start tag=$tag mode=$mode params=${params:-package} cases=$cases noise=$noise gui=$gui extra=$extra" | tee -a $LOG
IFS='|' read -ra CS <<< "$cases"
for os in "${CS[@]}"; do
  set -- $os; o=$1; s=$2
  bash $E/tools/run_exp.sh ${tag}_o${o}_s${s} mode=$mode ${params:+params=$params} eval=1 dur=180 maxlaps=10 \
    obs=$o seed=$s nseed=$s pose=pf gui=$gui $noise $extra 2>&1 \
    | grep -E "stopped:|laps=|mpcc solve|ERROR" | grep -v "params=" | sed "s/^/  $tag o$o s$s /" | tee -a $LOG
done
echo "[$(date +%H:%M)] $tag done" | tee -a $LOG
python3 $E/analysis/eval_summary.py $tag --runs $E/runs | tee -a $LOG
