#!/bin/bash
# [1208_v2] 밤 배치: (E2 학습이 끝난 뒤) 빌드 -> E3(3차원) 학습 -> 시험 seed 최종 비교 + E3 ablation.
#   bash svg_mppi_exp/rl/night_batch.sh <E3 학습 시간[h]>
# 학습과 평가(run_exp.sh)는 동시에 돌리지 않는다 (run_exp.sh 가 모든 ros2 프로세스를 끈다).
set -u
HOURS=${1:-8}
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
E="$(cd "$HERE/.." && pwd)"
R=$E/results/1208_v2
S=/tmp/claude-1000/s/319226504929/scratchpad/home   # learn_grid 용 HOME (~/shared_dir -> 저장소)
log() { echo "[$(date +%F' '%T)] $*"; }

while pgrep -f "train_sac.py --name E2" > /dev/null; do sleep 30; done
log "E2 done"

log "build svg_mppi (rl_agent ablation option)"
( set +u   # ROS setup scripts read unset variables (12/08: set -u made this build silently fail)
  source /opt/ros/humble/setup.bash && source ~/forza_ws/race_stack/install/setup.bash && cd ~/forza_ws/race_stack && \
  colcon build --packages-select svg_mppi 2>&1 | tail -2 )

log "E3 training ${HOURS} h"
bash "$HERE/run.sh" train_sac.py --name E3 --act-dim 3 --actors 2 --hours "$HOURS" --warmup 5000 --torch-threads 1 --seed 30000 \
  --params "$E/configs/rl/rl_base_k.yaml" --out "$E/rl_runs/E3" > "$E/rl_runs/E3.log" 2>&1
log "E3 done: $(tail -1 "$E/rl_runs/E3.log")"

mkdir -p "$R/policies"
cp "$E/rl_runs/E2/actor_latest.npz" "$R/policies/E2_final.npz"
cp "$E/rl_runs/E3/actor_latest.npz" "$R/policies/E3_final.npz"
( cd "$R/policies" && sha256sum *.npz > SHA256SUMS )

P=$R/policies
log "final comparison on test seeds 3001-3003"
cd "$S" && HOME=$S PYTHONUSERBASE=/home/misys/.local python3 $S/shared_dir/svg_mppi_exp/tools/learn_grid.py \
  --csv "$R/final_cmp.csv" --stage fin --obs "1 3 5" --seeds "3001 3002 3003" --laps 10 \
  --cfg A="$E/configs/learn1/s2_best_guide.yaml" --cfg B="$E/configs/learn1/s4_best_t38.yaml" \
  --cfg Bk="$E/configs/rl/B_kappa08.yaml" \
  --cfg C="$E/configs/rl/rl_base_k.yaml" --cfg D="$E/configs/rl/rl_base_k.yaml" \
  --cfg E2="$E/configs/rl/rl_base_k.yaml" --cfg E3="$E/configs/rl/rl_base_k.yaml" \
  --cfg-extra C="rl=1 rl_mode=rule" \
  --cfg-extra D="rl=1 rl_mode=sac rl_policy=$P/D1_0196932.npz" \
  --cfg-extra E2="rl=1 rl_mode=sac rl_policy=$P/E2_final.npz" \
  --cfg-extra E3="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz" \
  --note A="s2 baseline" --note B="optuna s4_best_t38" --note Bk="B + guide.max_ref_kappa 0.8" \
  --note C="rule speed (k base)" --note D="SAC speed D1 (trained on old base)" --note E2="SAC speed+radius" --note E3="SAC speed+radius+collision" \
  > "$R/final_cmp.log" 2>&1
log "final comparison done"

log "E3 ablation on test seeds"
cd "$S" && HOME=$S PYTHONUSERBASE=/home/misys/.local python3 $S/shared_dir/svg_mppi_exp/tools/learn_grid.py \
  --csv "$R/ablation_E3.csv" --stage abl --obs "1 3 5" --seeds "3001 3002 3003" --laps 10 \
  --cfg E3_fix_speed="$E/configs/rl/rl_base_k.yaml" --cfg E3_fix_radius="$E/configs/rl/rl_base_k.yaml" \
  --cfg E3_fix_cw="$E/configs/rl/rl_base_k.yaml" \
  --cfg-extra E3_fix_speed="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz rl_fix=0" \
  --cfg-extra E3_fix_radius="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz rl_fix=1" \
  --cfg-extra E3_fix_cw="rl=1 rl_mode=sac rl_policy=$P/E3_final.npz rl_fix=2" \
  > "$R/ablation_E3.log" 2>&1
log "ablation done"
