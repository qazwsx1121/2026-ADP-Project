#!/bin/bash
# [1208_v2] 확인 실험: 최종 비교(시험 seed 3001~3003)에서 고른 후보를 새 seed 4001~4006 에서 다시 비교한다.
#   bash svg_mppi_exp/rl/confirm_batch.sh
# 후보: C(규칙 속도), E3(SAC 3차원), E3_fix_radius(E3 에서 회피 반경만 설정값으로 고정 = 속도 + 충돌 비용)
# E3_fix_radius 는 시험 seed 결과를 보고 고른 조합이므로, 고를 때 쓰지 않은 seed 로 다시 확인한다.
# run_exp.sh 가 시작할 때 모든 ros2 프로세스를 끈다. 학습과 동시에 돌리지 않는다.
set -u
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
E="$(cd "$HERE/.." && pwd)"
R=$E/results/1208_v2
P=$R/policies
S=/tmp/claude-1000/s/319226504929/scratchpad/home   # learn_grid 용 HOME (~/shared_dir -> 저장소)
log() { echo "[$(date +%F' '%T)] $*"; }

( cd "$P" && sha256sum -c SHA256SUMS ) || { log "policy checksum mismatch"; exit 1; }

log "confirmation on new seeds 4001-4006"
cd "$S" && HOME=$S PYTHONUSERBASE=/home/misys/.local python3 $S/shared_dir/svg_mppi_exp/tools/learn_grid.py \
  --csv "$R/confirm.csv" --stage cnf --obs "1 3 5" --seeds "4001 4002 4003 4004 4005 4006" --laps 10 \
  --cfg C="$E/configs/rl/rl_base_k.yaml" --cfg E3="$E/configs/rl/rl_base_k.yaml" \
  --cfg E3_fix_radius="$E/configs/rl/rl_base_k.yaml" \
  --cfg-extra C="rl=1 rl_mode=rule" \
  --cfg-extra E3="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz" \
  --cfg-extra E3_fix_radius="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz rl_fix=1" \
  --note C="rule speed (k base)" --note E3="SAC speed+radius+collision" \
  --note E3_fix_radius="E3 with radius fixed to config default" \
  > "$R/confirm.log" 2>&1
log "confirmation done"
