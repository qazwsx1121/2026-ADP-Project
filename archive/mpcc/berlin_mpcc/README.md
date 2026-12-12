# berlin_mpcc — Berlin 장애물 회피 MPCC (byeongdsu)

Liniger et al.(2015) 방식의 Model Predictive Contouring Control(MPCC)을 ForzaETH 스택에 맞게 직접 구현한 주행 노드입니다.
플래너와 제어기를 하나의 최적화 문제로 풀며, LiDAR로 장애물을 검출해 회피 통로를 만듭니다.
CasADi 3.8.2 + IPOPT로 풀고, NLP는 C 코드로 미리 컴파일해서 씁니다.

이 폴더는 `apply_to_pc.sh`가 복사하지 않습니다 (`apply_to_pc.sh`는 Biased-MPPI만 설치).
[12/12] v32로 갱신, 지민혁의 출발 대기(`BERLIN_START_SETTLE`)를 합침. 개선 기록: [`exp_tools/results/1212_mpcc/README.md`](../exp_tools/results/1212_mpcc/README.md)
[12/10] 저장소 정리 때 `members/byeongdsu/berlin_mpcc/`에서 루트 `berlin_mpcc/`로 옮겼습니다 (`biased_mppi/`와 같은 높이).

## 폴더 구성

| 경로 | 내용 | race_stack 안의 위치 |
|---|---|---|
| `berlin_mpcc/` | MPCC 노드와 라이브러리 (아래 표) | `planner/local_planners/berlin_mpcc/` |
| `race_stack/stack_master/launch/` | `berlin_sim_launch.xml`(시뮬레이터 + 위치 추정), `berlin_mpcc_launch.xml`(MPCC 노드) | `stack_master/launch/` |
| `race_stack/stack_master/stack_master/` | `berlin_start.py`(평가 출발 자세로 위치 초기화), `berlin_model_odom.py`(명령·IMU 기반 오도메트리), `berlin_sensor_odom.py` | `stack_master/stack_master/` |
| `race_stack/race_stack.diff` | 기존 파일 수정분: `setup.py`(위 노드 등록), `package.xml`, `base_system_launch.xml`·`frenet_odom_republisher_launch.xml`·`ekf_launch.py`(`use_ekf` 인자), `particle_filter.py`(yaw 래핑, LiDAR 위치 보정) | race_stack 루트에서 `git apply` |
| `tools/` | 실험 도구: `mpcc_trial.sh`(ROS 1회 실행·요약), `run_trial.py`, `sim_ctl.sh`, `crash_timeline.py`, `gen_layouts.py`, `noise_relay.py`(센서 노이즈 주입), `sched_dev20.json`(개발용 장애물 배치 60개), `gen_layouts2.py`(Race Manager 배치 코드를 그대로 불러 ROS와 같은 랩별 배치 생성), `sched_n301.json`·`sched_n321.json`(시드 301~320 / 321~340 × 장애물 3·5개 × 10랩) | 주행에 사용하지 않음. 경로가 `/home/misys/forza_ws/...`로 고정되어 있음 |
| `results/` | ROS 실행 결과 원본 요약 | — |

`berlin_mpcc/` 파일:

| 파일 | 역할 |
|---|---|
| `vehicle_model.py` | F1TENTH Gym 단일궤도 모델 재현 (조향/가속 제한 포함) |
| `mpcc.py` | MPCC 정식화, 단계별 접선 선형화, 재선형화, 콜드/웜 IPOPT, 컴파일 캐시, 차체 길이 기준 벽 경계 |
| `obstacles.py` | LiDAR 장애물 검출·추적, 통과 방향 결정(시케인 포함), 통로·속도 제한 생성 |
| `scan_refine.py` | 거리장 기반 가우스-뉴턴 스캔-지도 정합 (위치 보정) |
| `mpcc_node.py` | ROS2 노드: 상태 추정, 지연 예측, 20 Hz 풀이, 100 Hz 명령 |
| `build_solver.py` | 솔버 라이브러리 사전 빌드 (약 2분, gcc 필요) |
| `sim_offline*.py`, `batch_offline.py`, `one_layout.py`, `one_sched.py`, `test_vehicle_model.py` | 개발용 오프라인 시뮬레이션·테스트 |

## 설치

```bash
# 1) 파일 복사 (이 저장소 루트에서)
RS=~/forza_ws/race_stack
cp -r berlin_mpcc/berlin_mpcc $RS/planner/local_planners/
cp berlin_mpcc/race_stack/stack_master/launch/*.xml $RS/stack_master/launch/
cp berlin_mpcc/race_stack/stack_master/stack_master/*.py $RS/stack_master/stack_master/
cd $RS && git apply /path/to/berlin_mpcc/race_stack/race_stack.diff

# 2) 의존성: CasADi 3.8.2 (개발 PC에는 pip --user로 설치되어 있었음)
pip3 install --user casadi==3.8.2

# 3) 빌드와 솔버 사전 컴파일
# [12/11] 수업 컨테이너는 복사 방식 설치라, 패치가 고친 4개를 모두 다시 빌드해야 EKF 끄기·파티클 필터 수정이 반영됨 (루트 README 참고)
cd $RS && source /opt/ros/humble/setup.bash && colcon build --packages-select stack_master particle_filter frenet_odom_republisher state_estimation
cd $RS/planner/local_planners/berlin_mpcc && python3 build_solver.py
```

`race_stack.diff`의 `particle_filter.py` 수정은 `race_stack_changes/particle_filter.diff`와 내용이 다릅니다. 두 개를 함께 적용할 때는 확인이 필요합니다.

## 실행 (터미널 3개, 모두 `~/forza_ws/race_stack`에서)

```bash
# 공통
source /opt/ros/humble/setup.bash && source install/setup.bash

# 터미널 1: 시뮬레이터 + 위치 추정 (평가 출발 자세 sim.yaml 사용)
ros2 launch stack_master berlin_sim_launch.xml

# 터미널 2: MPCC 주행 노드 (기본 최고 속도 8 m/s)
ros2 launch stack_master berlin_mpcc_launch.xml

# 터미널 3: Race Manager
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<SEED> num_obstacles:=<1|3|5>
```

`berlin_mpcc_launch.xml`은 아직 직접 실행해 보지 않았습니다. 아래 결과는 같은 노드를 `tools/mpcc_trial.sh`로 실행해 측정했습니다 (`python3 -u mpcc_node.py --drive --speed 8`).
[12/11] 공용 측정 도구 `exp_tools/tools/run_exp.sh mode=mpcc`가 `berlin_sim_launch.xml`과 이 launch 파일로 실행합니다 (루트 README의 MPCC 담당 절).

## 노드 입출력 (`mpcc_node.py`)

| 입력 | 용도 |
|---|---|
| `/scan` | 스캔-지도 정합(위치 보정), 장애물 검출 |
| `/pf/pose/odom` | 파티클 필터 위치 (정합 실패 시 대체) |
| `/vesc/sensors/imu/raw` | 요레이트 |

| 출력 | 내용 |
|---|---|
| `/drive` | 조향각, 속도 명령 (100 Hz) |

출발 대기 [12/11]: PF 위치·라이다·IMU가 `BERLIN_START_SETTLE`초(기본 1.5, 0이면 끔) 동안 계속 들어온 뒤 첫 계획을 세우고, 그 전에는 속도 0을 보냅니다. 노드를 켠 직후 시뮬레이터가 노드를 늦게 인식하면 첫 명령이 버려지는데, 노드의 구동기 모사와 PF(명령 기반 odom)는 차가 움직였다고 계산해 PF가 1.3~1.5 m 틀어진 채 출발했습니다 (대기 없이 21경우 중 8경우, 그중 5경우 출발 직후 충돌. 1.5초 대기로 63경우 모두 출발 위치 오차 0.01~0.02 m).

## Ground Truth 사용 여부

주행 노드는 GT를 쓰지 않습니다. 실행 중 구독 관계를 확인한 결과는 다음과 같습니다.

- `/car_state/odom_GT`, `/car_state/pose_GT`: 주행 노드 중 구독하는 노드가 없습니다.
- `/sim/obstacles`: 시뮬레이터 브리지만 구독합니다.
- `map→car_state/base_link` TF: RViz만 사용합니다.

`base_system_launch.xml`의 `ekf_odom_topic` 기본값은 `/car_state/odom_GT`입니다. 하지만 `berlin_sim_launch.xml`은 `use_ekf:=false`로 EKF를 끄고 `berlin_model_odom`을 씁니다. GT 오차 측정은 실험 도구에서만 했습니다.

## 결과 (ROS + F1TENTH Gym, 평가 출발 자세, 최대 10랩)

| 버전 | 최고 속도 | 조건 | 결과 |
|---|---|---|---|
| v8 | 12 m/s | 장애물 1개, 시드 2026/7/42 | 3개 모두 10랩 무충돌, 최고 6.84 / 7.00 / 6.97 s |
| v8 | 12 m/s | 장애물 3·5개, 시드 2026/7/42 | 6개 모두 충돌 (1~7랩 후) |
| v13 (현재) | 8 m/s | 장애물 3개, 시드 2026/7/42 | 3개 모두 10랩 무충돌, 최고 8.55 / 8.47 / 8.35 s |
| v13 (현재) | 8 m/s | 장애물 5개, 시드 2026 | 4랩 후 헤어핀 입구 시케인에서 벽 충돌 |

원본: `results/ros_v8.txt`, `results/ros_v13s8.txt`. 다른 시드(11/100/555)와 장애물 5개 검증은 진행 중입니다.

v8 → v13 변경:
1. 통과 방향 선택 버그 수정: 두 장애물 사이로 옆 이동 없이 지나갈 수 있어도 "지그재그 불가"로 판정하던 문제를 고쳤습니다.
2. 벽 경계를 기준점 위치가 아니라 차체 길이 구간(앞 0.5 m)의 최소 트랙 폭으로 계산합니다. 헤어핀 출구에서 앞 모서리가 벽에 닿던 문제입니다.
3. 장애물 근처 최고 속도를 5 m/s로 두고 미리 감속합니다. 앞 장애물 뒤에 가려진 장애물에 반응할 시간을 확보합니다.

시도했지만 채택하지 않은 것: 곡률 기반 여유폭(v9), LiDAR 시야 거리 기반 속도 제한(v10, 솔버 시간 2배), 지도 거리장 기반 벽 경계(v14, 헤어핀 출구에서 너무 관대).

## 외부 코드와 자체 구현 구분

- 알고리즘 참고: A. Liniger, A. Domahidi, M. Morari, "Optimization-based autonomous racing of 1:43 scale RC cars" (2015), https://github.com/alexliniger/MPCC. 코드는 복사하지 않고 정식화만 참고했습니다.
- 사용 프레임워크: CasADi / IPOPT (최적화), NumPy / SciPy (거리장, KD-tree).
- 자체 구현: 이 폴더의 모든 파일.
