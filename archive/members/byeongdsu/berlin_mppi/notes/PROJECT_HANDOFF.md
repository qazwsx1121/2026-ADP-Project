# Berlin 자율주행 프로젝트 인수인계

## 1. 환경과 Git

- 실제 작업 경로 `/home/misys/forza_ws/race_stack`, ROS 설치 오버레이 `race_stack/install`. 컨테이너에서 Ubuntu 22.04.4 LTS, ROS 2 Humble. i7-10700K(16 논리 CPU), RTX 3080(10 GiB), RAM 31 GiB. 현재 컨테이너 이미지 태그는 내부에서 확인 불가. 저장소 x86 Dockerfile 기반은 `osrf/ros:humble-desktop`, compose의 NUC 태그는 `nuc_forzaeth_racestack_ros2:humble`. 과제 기준/제출 태그는 각각 `misys:forza_full`, `misys:final_demo`.
- 로컬 `main` HEAD `a30af44efa57017bbacc0aab9be5f0f98d5d5bee`. staged는 `.gitmodules`, `planner/local_planners/MPPI-Generic` 추가. unstaged는 post-create, PF, controller 활성화 설정, base launch, stack_master package/setup, EKF 및 Frenet 런치. untracked는 `planner/local_planners/berlin_mppi/`, `stack_master/launch/berlin_sim_launch.xml`, `stack_master/stack_master/berlin_{sensor_odom,start}.py`. 별도 기존 worktree `/tmp/adp-mppi-followup.0Zh6wC`의 `feat/berlin-mppi-followup`은 `8a14e88`; 최신 실험은 아래 로컬 경로에 있다.

## 2. 레이스 스택과 재현

이 문서에서 **D**는 `/home/misys/forza_ws/berlin-speed-data.WiRZGW`, **S**는 `/tmp/berlin-seeded.rUrqnq/build/libberlin_mppi_solver.so`다. 기본 런치는 시뮬레이터, RViz, PF, 지도·웨이포인트 발행기와 센서 오도메트리를 띄운다. 실험 드라이버는 별도 프로세스다.

- `berlin_sensor_odom.py`는 `/drive`와 `/vesc/sensors/imu/raw`로 `/early_fusion/odom`을 만든다. PF(`particle_filter/particle_filter/particle_filter.py`의 `odomCB`, `lidarCB`, `MCL`)가 이를 `/scan` 및 정적 지도와 결합해 `/pf/pose/odom`을 낸다. PF 속도는 이 센서 오도메트리의 추정치다.
- `D/driver.py`의 `Planner.make_grid/reference/update`는 `/map`, `/global_waypoints`, `/scan`, `/pf/pose/odom`을 받아 점유 거리장과 회피 기준선을 만든다. CUDA MPPI가 궤적을 계산해 `/local_waypoints` 발행. `PurePursuit.update/braking_path_clear`가 앞쪽 목표점을 따라 `/drive`를 발행한다. 스택의 주행 경로는 이 단일 MPPI+PP 프로세스다.
- Generic MPPI upstream `abcd1ab419cb27efa113573932adbde1e0380835`. `VanillaMPPIController` + colored noise, 운동학적 bicycle(상태 x/y/yaw/v, 입력 조향/가속), 샘플 비용의 지수 가중으로 제어열 갱신. 자체 `RaceCost`, 초기 제어열, 경로 검증·재탐색은 `D/solver-source/solver.cu`의 `berlin_mppi_plan` 주변과 `bicycle.cuh`. 실험용 S는 nominal 포인터가 있는 ABI. 작업 트리의 `build/berlin_mppi/libberlin_mppi_solver.so`는 예전 ABI이며 빈 트랙 고속 드라이버와 짝을 이룬다.
- Berlin `stack_master/maps/berlin/global_waypoints.json`의 오프라인 IQP 최소곡률 레이스라인과 shortest-path 데이터를 `planner/global_planner/global_planner/global_trajectory_publisher.py`가 발행. 생성부는 같은 패키지 `global_planner_logic.py`의 `trajectory_optimizer` 호출. 기본 드라이버는 IQP 기하/곡률을 읽고 속도를 런타임에 다시 계산한다. 저장된 `vx_mps`는 80% 프로파일 실험에서 추가로 사용했다.
- GT 자세 시연은 `D/gt-rviz.fSngFC/driver-gt.py`에서 자차 입력을 `/car_state/odom_GT`로 전환하고 장애물은 LiDAR로 처리. `D/gt-teacher.WTYx1Q/teacher.py`는 여기에 `/sim/obstacles`의 map-frame PoseArray를 사용해 회전된 0.30 m 사각형을 거리장에 반영한다. GT는 오프라인 교사 전용이다. 기본 Berlin 런치는 PF로 고정되며, 독립 드라이버의 입력 전환은 런치의 `pose_source`와 별개다.

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch stack_master berlin_sim_launch.xml
```
별도 터미널에서 같은 ROS 환경을 로드한 뒤 실행. RUN은 새 디렉터리 경로이고 D와 S는 위 절대 경로로 지정한다.
```bash
ros2 topic info /drive
python3 -u "$D/run_trial.py" 5 "$RUN" 6.2 10 2047 "$D/driver.py" "$S"
# GT 교사 검증
python3 -u "$D/run_trial.py" 3 "$RUN_GT" 6.2 3 2047 "$D/gt-teacher.WTYx1Q/teacher.py" "$S"
```

## 3. 실제 장애물 기준 파라미터

- 속도 상한 6.2 m/s. 기준 속도는 전역 상한, 전방 곡률(횡가속도 3.6 m/s²), 전방 여유의 최소로 정한다. 기준 가속 +1.85, 제동 1.8 m/s², 응답 0.22 s. MPPI 모델 가속 범위 −3/+2 m/s², 센서 오도메트리 제한 −3/+2. 시뮬 물리 상한은 별도로 20 m/s, 9.51 m/s².
- MPPI 30 스텝 × 0.05 s(1.5 s), 1024 샘플, 기본 1 iteration/호출, λ=2.0, α=1.0. colored noise 표준편차 조향 0.23 rad, 가속 1.0 m/s², 지수 1.5/1.0. 비용은 위치제곱 12, 방향 `2(1−cos Δψ)`, 속도오차제곱 2, 여유 부족 `85·max(0,0.38−clearance)²`; 0.19 m 미만 충돌 비용 10000, terminal 0.
- 거리장 500×500, 0.05 m 셀, 차체 원 중심 오프셋 −0.19/0/+0.19 m, 반경 0.19 m. PP 제동 경로 검사 0.22 m, 좁은 통로 추종 후보 최고 1.55 m/s. PP lookahead `0.25+0.21v` m, 현재 여유 0.45 m 미만이면 ×0.8. 조향 ±0.4189 rad, 예측 조향률 3.2 rad/s, 휠베이스 0.3302 m. 속도는 MPPI 목표 웨이포인트의 속도에서 제동·짧은 경로 제한을 적용. 플래너 50 ms, PP 25 ms 타이머.
- 실행 중 `/particle_filter` 확인값은 입자 3000, scan stride 9, 최대 거리 30 m, `rm`/RangeLibc variant 2, 방향 112 bins, motion dispersion x/y/θ=0.02/0.01/0.1, sigma_hit=2.0, squash=2.2, z_hit/max/rand/short=0.25/0.07/0.12/0.01. 설정 참고 `particle_filter/config/localize.yaml`.

## 4. 실험 이력과 남은 문제

SVG-MPPI+PP의 느린 랩에서 출발해 CUDA Generic MPPI로 교체했다. 이후 좁은 통로 후보, PP 전환·제동 스윕, 차체 여유에 따른 경로 복구를 추가해 2047/5에서 10랩 무충돌을 두 번 기록했다. 2026/3은 기존 수집에서 5번째 랩 회피 중 경로 거절로 정지했다. 2026/5의 기존 S자 정지는 일부 회차에서 발생했으며 통과 불가능 판정은 없다.

2047/5에서 PP 재가속 폭 0.10→0.25 m/s는 9랩·17.14초, 횡가속 3.8/4.0은 10랩·16.43/16.67초이나 두 후보 총 176.07초로 기준 173.72초보다 느렸다. 디버그 출력 축소 두 회차도 갱신 95백분위 약 72~74 ms로 개선이 재현되지 않았다. 빈 트랙 속도 상한 10.0은 1회 벽 충돌, 재주행 3랩·10.969초. 80% 저장 속도 프로파일은 10랩·11.840초로 고속 기준보다 느렸다. PP 단독 중심선은 10랩·13.800초. 레이스라인 직접 추종은 조기 정지했고 중심선 결과와 MPPI 결과에는 경로 차이가 있다.

## 5. 기존 결과

속도는 실제 계측치로 검증한 공통 집계가 없어 **미측정**. 아래 PLAN 시간은 Python 로그의 중앙값 ms이며 CUDA 커널 단독 시간과 다르다. 폴더는 D 기준.

| 입력 / 장애물 / 시드 | 최단 s | 무충돌 랩 | 충돌·종료 | PLAN ms | 결과 폴더 / 드라이버 |
|---|---:|---:|---|---:|---|
| PF / 5 / 2047 | 16.49 | 10 | 0회  | 0.71 | `prior-obs5/pathbrake-margin-log` / `prior-obs5/driver-pathbrake-margin-log.py` |
| PF / 5 / 2047 | 16.58 | 10 | 0회  | 0.73 | `prior-obs5/pathbrake-margin-repeat` / `같은 기준 드라이버` |
| PF / 3 / 2026 | 17.11 | 4 | 0회 5번째 랩 정지 | 0.63 | `seed-2026-obs-3` / `driver.py` |
| PF / 0 / 2026 | 11.091 | 10 | 0회  | 0.69 | `cap94-endurance.J164vZ/result` / `empty-speed-sweep/driver-9.4.py` |
| PF / 0 / 2026 | 11.59 | 1 | 1회 벽 충돌, 2번째 랩 | 0.61 | `empty-speed-sweep/cap-10.0` / `empty-speed-sweep/driver-10.0.py` |
| PF / 0 / 2026 | 10.969 | 3 | 0회  | 0.68 | `cap10-view.j8hc8E/result` / `동일 10.0 드라이버` |
| GT 자차 / 3 / 2047 | 16.5 | 3 | 0회  | 0.76 | `gt-rviz.fSngFC/result` / `gt-rviz.fSngFC/driver-gt.py` |
| GT 교사 / 3 / 2047 | 16.86 | 3 | 0회  | 0.76 | `gt-teacher.WTYx1Q/result` / `gt-teacher.WTYx1Q/teacher.py` |

16초대 기준 재현에는 **6.2 m/s + S + 실제 사용 드라이버**가 필요하다. 2047/5 기록 16.49·16.58초는 위 보관본(합계 173.72·175.13초). 같은 계열의 계측용 `D/driver.py`로 수집한 전체 10조건은 `D/index.csv`에 있으며 2047/5는 9랩·16.64초였다. 드라이버와 두 솔버 SHA-256은 `D/build-inputs.sha256` 참고. GT 교사의 확인 범위는 2047/3의 3랩뿐이다.

## 6. 자동화 및 7. 학습 상태

- `D/run_trial.py`는 `berlin_start`로 같은 출발 자세를 발행한 뒤 Race Manager 배치 로그를 기다려 드라이버를 시작한다. 180초/목표 랩/충돌 또는 5초간 0.10 m 미만 이동에서 종료하고 자식에 SIGINT를 보낸다. 수동 재실행 전 `/drive` publisher 0 확인. `D/collect.sh`, `collect-empty-speed.sh`는 순차 수집, `summarize.py`, `limit_counts.py`는 JSON/CSV 집계. 결과는 실행 폴더의 JSON·manager/drive 로그 및 `D/index.csv`, `limit-counts.csv`, `empty-speed-sweep/index.csv`.
- 상한은 CLI, 나머지는 실험 드라이버 사본으로 변경 가능. Optuna는 현재 Python에서 미설치이며 실행기와 연결한 코드는 확인되지 않았다. 병렬은 ROS_DOMAIN_ID, 시뮬·기록 경로 분리와 GPU 경합 검증이 필요하며 현재 실행기는 단일 시뮬 순차 방식이다.
- `ros2 bag record`로 PF·GT·LiDAR·명령·장애물을 동시에 수집하는 토픽 연결을 확인했다. `D/offline-training.s4VJkP/2026-3-bag`는 기록 중 SQLite 잠금으로 미완료, 2047/5 후속 수집 미실행. 활성 SQLite bag을 읽으면서 분석하지 말고 종료와 metadata를 확인한 후 열 것. GT 교사의 기존 `MPPI_PATH`에는 선택 궤적이 있으나 센서와 동기화한 학습 데이터셋은 아직 없다.
- 회피 학생 신경망은 미구현·미학습. 로컬 Python에서 NumPy/SciPy/PyTorch 모듈 발견, CUDA 학습 환경 실증은 없음. `D/offline-training.s4VJkP/yaw_fit.py`는 신경망이 아닌 오프라인 조향 지연·스케일 회귀. 부분 bag의 같은 주행 내 검증 구간에서 요레이트 RMSE 0.345→0.178 rad/s, 타 시드 검증 전. 학생안은 LiDAR+PF+지도 입력으로 경로·속도 후보를 내고 MPPI가 최신 거리장과 제동 조건으로 검증하는 구조다.

## 8. 다음 개발에서 보존할 것

- 장애물 조건에서 전역 6.2 상한이 기준 속도를 결정한 비율은 약 1%. 5개 조건은 곡률 약 48%, 여유 약 51%였다. GPU 계산보다 곡률·여유 제한, 회피 경로와 PP 실행 가능성의 불일치가 유력하다. 로그 상관관계로 원인이 확정된 것은 아니다.
- 장애물 안정 기준은 2047/5의 6.2 설정. 빈 트랙 최속 관측은 10.0의 10.969초이며, 검증된 10랩 기준은 9.4의 11.091초·112.650초다. GT 교사는 먼저 여러 시드의 1/3/5에서 검증하고, 이후 시각을 맞춘 센서 입력과 교사 경로·속도를 수집한다. 기준 대비 연속 무충돌 랩과 최단 랩을 함께 판정한다.
- F1Tenth Gym과 Race Manager는 제공 코드를 유지. 평가 중 GT 사용, 후진, 구간 좌표·웨이포인트 인덱스 하드코딩, 장애물 조건별 설정 변경 금지. 최종 주행은 오프라인 동일 설정. PF 입력, 고정 출발 재현, PP 제동 검사 및 solver/driver ABI 쌍을 보존한다.
