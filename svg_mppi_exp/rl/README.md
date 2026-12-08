# RL 기반 Adaptive SVG-MPPI (1208_v2)

SVG-MPPI는 그대로 저수준 제어기로 두고, 학습이 끝난 **고정 정책**이 10 Hz로 센서·차량 상태를 보고 MPPI 파라미터(속도 배율, 회피 반경, 충돌 비용 배율)를 정합니다. 학습은 SAC(Stable-Baselines3)로 하고, 평가 때는 numpy만으로 추론합니다.

분석·설계·규정 해석·처리량 측정은 [`docs/rl_adaptive_plan.md`](../../docs/rl_adaptive_plan.md)에 있습니다.

```
svg_mppi_node (C++)                                         rl_agent_node.py (평가) / train_sac.py actor (학습)
  라이다·pf 위치·레이스라인·guide·MPPI 통계
  → 특징 15개 (/mppi/rl_obs, 10 Hz, seq)  ─────────────────►  고정 정책 (numpy MLP 2x64, 결정적 출력)
  ◄─ /mppi/rl_action (seq, a ∈ [-1, 1]^k) ──────────────────┘
  범위 clamp → 변화율 제한 → 제어 주기 시작에 한 번 적용
  0.3 s 무응답·NaN → 설정 파일 값으로 복귀
  → SVG-MPPI 조향 + ref SDF 속도 → /drive (발행 주체는 이 노드 하나)
```

## 규정과 관련된 동작

- `rl.enable: false`(기본값)이면 기존과 같은 동작입니다(같은 설정·seed로 10바퀴 재현 확인: `results/1208_v2/identity_check.csv`).
- 정책 입력은 노드 안에서 만든 특징뿐입니다: 속도, yaw rate, 레이스라인 횡오차·방향 오차, 현재·전방 곡률, 전방 장애물 거리(라이다), 회피 경로 횡여유·벽 여유, guide offset, MPPI 충돌 샘플 비율, 최근 조향 방향 전환 수, 직전 적용 값. 절대 좌표, 진행 거리 s, waypoint 번호, 장애물 seed는 넣지 않습니다. `/car_state/odom_GT`는 구독하지 않습니다.
- 평가 중 가중치는 바뀌지 않습니다(온라인 학습 코드가 평가 노드에 없음). 장애물 수와 관계없이 같은 정책 파일과 같은 설정 파일을 씁니다.
- 회피 반경 하한은 검증된 `local_costmap.circle_radius`(0.15 m = 차 반폭 0.10 + 0.05)입니다. 노드가 더 작은 하한을 막으므로 정책은 여유를 늘릴 수만 있습니다.
- `/sim/collision`은 학습 보상과 에피소드 종료에만 씁니다(학습 실행기 `ros_link.py`). 평가 경로(`rl_agent_node.py`, `svg_mppi_node`)는 구독하지 않습니다.
- 교수님이 확인한 사항과 팀의 해석은 계획 문서 5절에 나눠 적었습니다.

## 파일

| 파일 | 역할 | 평가에 필요 |
|---|---|---|
| `svg_mppi/src/svg_mppi_node.cpp` | 특징 생성, action 적용(clamp·변화율·fallback), 에피소드 리셋(`/mppi/rl_reset`) | O |
| `svg_mppi/scripts/rl_agent_node.py` | 고정 정책 노드 (`mode:=sac` 정책 파일 / `rule` 규칙 비교군 / `const`) | O |
| `svg_mppi/scripts/rl_policy.py` | 관측 형식, numpy MLP 추론, 규칙 정책 | O |
| `svg_mppi/policies/*.npz` | 학습된 정책 (colcon이 `share/svg_mppi/policies`에 설치) | O |
| `svg_mppi_exp/configs/rl/*.yaml` | RL 설정 (`rl:` 블록: 범위·변화율·timeout) | O |
| `rl/sim_instance.py` | 학습용 시뮬레이션 인스턴스 1개 (ROS_DOMAIN_ID 분리, 자기 프로세스 그룹만 종료, RViz 끔) | |
| `rl/ros_link.py`, `rl/episode_env.py` | 인스턴스와 연결, reset/step, 보상 | |
| `rl/train_sac.py` | 분산 SAC: actor N개(실시간 주행, numpy 추론) + learner(SB3) | |
| `rl/smoke_rl.py`, `rl/bench_parallel.py`, `rl/scan_rate.py` | 경로 점검, 병렬 처리량 측정 | |
| `rl/compare_report.py`, `rl/train_curves.py` | 비교 표·그림, 학습 곡선 | |
| `rl/run.sh` | ROS 환경 + `pylib_rl`(SB3) 경로를 잡고 위 스크립트 실행 | |
| `pylib_rl/` | stable-baselines3 2.4.1 (`--no-deps`; torch·gymnasium·numpy는 컨테이너 것 사용). 학습 전용 | |

## 실행

```bash
# 점검 (인스턴스 1개, 약 2분): 관측 주기, 리셋, action 반영, fallback
bash svg_mppi_exp/rl/run.sh smoke_rl.py --out svg_mppi_exp/results/1208_v2/smoke1

# 학습 (actor 2개 = 이 PC에서 실시간을 지키는 최대, 결과: svg_mppi_exp/rl_runs/<name>/)
bash svg_mppi_exp/rl/run.sh train_sac.py --name D1 --act-dim 1 --actors 2 --hours 3 --warmup 5000 --torch-threads 1
python3 svg_mppi_exp/rl/train_curves.py svg_mppi_exp/rl_runs/D1

# 평가 조건(run_exp.sh eval=1, 자동 복구 없음, pf)으로 정책 주행
bash svg_mppi_exp/tools/run_exp.sh <tag> eval=1 obs=3 seed=3001 nseed=3001 pose=pf init_source=map \
  init_x=0.5 init_y=1.25 init_yaw=-0.7 params=<configs/rl/...yaml> rl=1 rl_mode=sac rl_policy=<actor.npz>

# 직접 실행 (터미널 T2 대신)
ros2 launch svg_mppi svg_mppi_launch.xml params:=<rl yaml> rl:=true rl_policy:=$(ros2 pkg prefix svg_mppi)/share/svg_mppi/policies/<policy>.npz
```

- 학습 중에 `run_exp.sh`(또는 `learn_grid.py`)를 돌리면 안 됩니다. `run_exp.sh`는 시작할 때 PC의 모든 ros2 프로세스를 끕니다.
- 학습 실행기는 `OMP_WAIT_POLICY=PASSIVE`로 MPPI 스레드의 대기 spin을 끕니다(학습 전용, 알고리즘·스레드 수 같음). 평가 실행은 이 설정을 쓰지 않습니다.

## 결과 (12/09, 시험 seed 3001~3003 x 장애물 1/3/5, 10바퀴, 평가 조건)

자세한 표와 해석은 계획 문서 13·14절, 그림은 `results/1208_v2/final_cmp/compare.png`, `results/1208_v2/ablation_E3/compare.png`.

| 설정 | 충돌한 run | 평균 연속 랩 | 완주 랩 평균 | 최고 랩 |
|---|---|---|---|---|
| B Optuna (`s4_best_t38`) | 4/9 | 7.33 | 13.84 | 12.71 |
| C 규칙 속도 | 2/9 | 8.67 | 13.29 | 12.48 |
| E3 SAC 3차원 | 3/9 | 8.11 | 13.13 | 12.34 |
| E3 + 반경 고정 (ablation) | 2/9 | 8.33 | 13.12 | 12.22 |

- 학습: D1 19.7만, E2 19.6만, E3 51.5만 transition (`rl_runs/*/curves.png`).
- 충돌 면에서 RL이 규칙 기반이나 Optuna 설정보다 확실히 낫다고 할 수 없다(설정당 9 run, 1~2 run 차이). E3는 B보다 완주 랩이 0.7 s 빠르다.
- ablation: 속도와 충돌 비용 배율은 쓸모가 있었고, 회피 반경은 고정해도 나빠지지 않았다.
- 연속 랩은 채점기 teleport 무효를 끊김으로 보지 않은 값이다. 이 PC에서 디스크 쓰기가 몰리면 채점기가 GT를 놓쳐 차가 움직이지 않았는데도 랩을 무효로 한다(계획 문서 12·13절). 평가 중에는 같은 PC에서 무거운 디스크 작업을 하지 않는다.

## 오프라인(Docker) 평가

평가 추론은 numpy만 씁니다. torch, SB3, 인터넷이 필요 없습니다. 정책 파일은 `svg_mppi/policies/`에 넣고 colcon 빌드로 `install/svg_mppi/share/svg_mppi/policies/`에 설치합니다. 컨테이너에 저장소를 적용하고(`apply_to_pc.sh`) 빌드하면 그 안에 코드·설정·정책 파일이 모두 들어갑니다. 정책 파일의 sha256은 결과 폴더에 같이 기록합니다.

## 외부 라이브러리와 참고 문헌

- Stable-Baselines3 2.4.1 (MIT), PyTorch 2.x CPU, Gymnasium 0.29 — 학습 전용
- Haarnoja et al., "Soft Actor-Critic Algorithms and Applications", arXiv:1812.05905, 2018
- Honda et al., "Stein Variational Guided Model Predictive Path Integral Control", ICRA 2024 (arXiv:2309.11040), 공식 코드 kohonda/proj-svg_mppi (MIT)
