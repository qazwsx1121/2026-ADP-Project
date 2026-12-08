#!/bin/bash
# [1208_v2] RL 도구 실행 래퍼: ROS 환경 + 학습 전용 라이브러리(pylib_rl: stable-baselines3) 경로를 잡고 python 스크립트를 실행.
#   bash svg_mppi_exp/rl/run.sh <script.py> [args...]     예) bash svg_mppi_exp/rl/run.sh smoke_rl.py --out /tmp/smoke
# 평가용 run_exp.sh 와 동시에 실행하지 말 것 (run_exp.sh 가 시작할 때 모든 ros2 프로세스를 끈다).
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
export PYTHONPATH="$HERE/../pylib_rl${PYTHONPATH:+:$PYTHONPATH}" TF_CPP_MIN_LOG_LEVEL=3 PYTHONUNBUFFERED=1
script=$1; shift
exec python3 "$HERE/$script" "$@"
