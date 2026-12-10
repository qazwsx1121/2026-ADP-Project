# svg_mppi — ForzaETH race stack용 SVG-MPPI 컨트롤러 (8조)

공식 SVG-MPPI 코드(kohonda/proj-svg_mppi, ICRA 2024)를 컴파일해서 **플래너**로 쓰고,
그 최적 예측 궤적을 **Pure Pursuit(PP)** 컨트롤러가 따라가며 `/drive`로 조향을 내는 ROS 2 노드 패키지입니다.

```
/scan  /car_state/odom  /global_waypoints_scaled   →  svg_mppi_node  →  /drive
```

| 파일 | 내용 |
|---|---|
| `src/svg_mppi_node.cpp` | 공식 ROS 1 노드 3개(reference_sdf_generator, local_costmap_generator, mppi_controller_ros)를 ROS 2 노드 하나로 옮긴 것 |
| `config/svg_mppi.yaml` | 공식 설정값 그대로 (thread_num만 6으로) |
| `launch/svg_mppi_launch.xml` | 실행 파일 (`mpc_mode:=svg_mppi` 또는 `forward_mppi`) |
| 알고리즘 본체 | `~/shared_dir/proj-svg_mppi/src/mppi_controller` (공식 코드 + 8조 옵션 1건, 아래 "공식 코드 수정" 참고) |

## 설치 (컨테이너 안)
```bash
cd ~/shared_dir && git clone https://github.com/kohonda/proj-svg_mppi.git   # 공식 코드 (race_stack 밖에 둘 것)
# svg_mppi 폴더를 ~/forza_ws/race_stack/controller/ 안에 넣기 (VS Code 드래그)
cd ~/forza_ws/race_stack
colcon build --packages-select svg_mppi
source install/setup.bash
```

## 실행
```bash
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=gt   # T1
ros2 launch svg_mppi svg_mppi_launch.xml                                            # T2 (스택 기본 PP/TLN 대신, 기본 설정 svg_mppi_light.yaml)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=0   # T3
```
- 일반 MPPI와 비교: `ros2 launch svg_mppi svg_mppi_launch.xml mpc_mode:=forward_mppi`
- **기본 설정은 가벼운 `svg_mppi_light.yaml`** (12/06부터, 실험·검증에 쓴 설정): 공식 대비 샘플 8000→3000, 기울기 샘플 100→50, 레이스라인 지도 20 m→12 m, 스레드 4
- 공식 샘플 수로 돌리기: `ros2 launch svg_mppi svg_mppi_launch.xml params:=$(ros2 pkg prefix svg_mppi)/share/svg_mppi/config/svg_mppi.yaml` (i5-8500에서는 계산 약 43 ms로 25 ms 초과)
- 파라미터 1회 변경: `config/svg_mppi.yaml` 수정 후 다시 실행 (빌드 불필요, `--symlink-install`이 아니면 빌드 1회)

## 확인용 토픽
| 토픽 | 내용 |
|---|---|
| `/mppi/best_path` (Path) | 선택된 예측 궤적 — RViz에서 Add → By topic |
| `/mppi/local_costmap` (Map) | 라이다로 만든 충돌 지도 (차 기준) |
| `/mppi/candidate_paths` | 샘플 궤적 100개 (`visualize_candidates:=true`일 때) |
| `/mppi/calculation_time` | 한 주기 계산 시간 [ms] — 25 ms 안이어야 함 |
| `/mppi/collision_rate` | 샘플 중 충돌 비용이 있는 비율 |

## 공식 코드와 다른 점
- ROS 1 → ROS 2, 노드 3개 → 1개 (계산 내용은 동일하게 옮김)
- 레이스라인을 CSV 대신 스택의 `/global_waypoints_scaled`에서 받음 → `speed_scaling.yaml` 배율이 그대로 적용
- 위치를 TF 대신 `/car_state/odom`에서 받음 → `pose_source:=gt|pf`가 그대로 적용
- 라이다 점 처리에 PCL을 쓰지 않음 (공식 설정에서 꺼져 있던 필터들은 생략)
- `drive_publish_enabled` 스위치 추가 (TLN과 동일)
- 레이스라인 지도(reference SDF)는 공식처럼 제어와 **별도 스레드**에서 갱신
- 로봇 프레임은 `/car_state/odom`의 child_frame_id를 자동 사용 (우리 스택: `car_state/base_link`)
- 25 ms를 넘기면 로그에 단계별 시간이 찍힘: `copy_sdf / costmap / solve / ref_sdf thread`
- **조향은 Pure Pursuit** (`pp.*`, 12/02 팀 결정, 12/06 기본값): SVG-MPPI의 최적 예측 궤적(`/mppi/best_path`) 위에서 lookahead L = `lookahead_offset` + `lookahead_time` × 속도(0.6~3.0 m)인 점을 골라 조향. MPPI 첫 조향 입력은 내보내지 않음. 속도는 레이스라인 속도 x `reference_sdf.reference_speed_scale`.
  - `pp.enable` (기본 true)은 시작할 때만 정하는 설정(read-only). 주행 중 컨트롤러 전환 없음. false는 MPPI 조향과 비교하는 실험용.
  - 12/03에 "샘플 충돌 비율이 높으면 MPPI 조향을 쓰는" 전환 기능을 시험했으나, 컨트롤러를 고르는 MUX 구조라서 12/06에 코드에서 삭제.
  - 12/06에 "MPPI가 각 후보를 PP가 실제로 따라간 궤적으로 평가"하는 방식도 시험했으나 삭제. 진단 기록으로 보니 실제 차는 PP 추종 모델보다 MPPI 궤적 자체를 더 가깝게 따라감(0.45초 뒤 오차 평균 0.03 m 대 0.04~0.055 m). 그래서 이 모델이 코너 자르기를 과하게 예측해 고속 코너(s≈18)에서 바깥 벽 충돌을 만들었음.
- **기준 속도 배율** (`reference_sdf.reference_speed_scale`, 12/07 기본 1.0 → 1.2): 레이스라인 속도(speed_scaling.yaml global_limit 0.5 적용됨)에 곱하는 배율. global_limit 0.5 는 평가 규칙이 아님(사용자 확인). 21경우(장애물 1/3/5 x seed 7, 노이즈 켬) 비교: 1.0 최고 랩 약 15.5초 / 연속 랩 158 / 10랩 완주 11, 1.2 약 12.9초 / 156 / 13, 1.3 약 12.0초 / 142 / 10. 1.2 장애물 5개의 충돌 2회는 pf 위치 오차가 커진 뒤였음(속도를 더 올리면 pf 가 흔들릴 위험).
  - **12/10 기본 1.2 → 1.5** (아래 `guide.real_units` 1, `guide.return_d` 0.2, `guide.lookahead` 10 / `max_range` 10.5, `ref_path_map_width/height` 16 과 함께). 21경우 3회씩, 노이즈 켬: 1.2 연속 랩 171/180/169 (평균 173.3), 최고 랩(장애물 1/3/5) 12.85/12.95/13.25 → 1.5 181/149/161 (평균 163.7), 10.5/11.0/11.4. 장애물별 평균 연속 랩 1.2 = 70/58.7/44.7, 1.5 = 61.3/53/49.3 (장애물 1개에서 21번 중 5번 충돌, 1.2 는 0번).
  - 같은 조건 속도 곡선 (21경우, 연속 랩 합): 1.3 165, 1.4 155, 1.5(10 m 시야 없이) 158/157, 1.6 113 (10 m 시야 132), 1.7 91 (10 m 시야 109). 장애물 없이 1.7 = 9.48초 완주, 1.85·2.0 은 첫 커브에서 미끄러짐(레이스라인 속도는 횡가속도 12 m/s² 기준이라 시뮬 차 접지 한계를 넘음). 1.6 이상은 커브 안에서 장애물 때문에 제동할 여유가 없어 회전·미끄러짐 충돌이 크게 늘어남.
  - 빠를수록 pf 위치 오차도 커짐 (중앙값 1.2 에서 0.17 m → 1.7 에서 0.25 m, 급제동 때 방향 오차 최대 0.44 rad).

### 공식 코드 수정 (12/05)
- `common.q_steer_rate` (기본 0 = 공식 동작): 예측 조향각 변화율의 제곱 × 가중치를 비용에 더함. `common.hpp`, `mpc_base.hpp`, `mpc_base.cpp`에 `[team 8` 주석으로 표시.
- 본 검증(pf, 장애물 3개 14 seed, 1·5개 각 7 seed)에서 0.01은 떨림 6~17% 감소, 연속 랩 같음, 최고 랩 약 0.13초 느림 → 설정값 0 유지.
- 같은 실험용으로 노드에 `smoothing.sg_enable`(조향 SG 평활화, 기본 false)을 추가. 헤어핀에서 조향이 늦어 충돌해서 쓰지 않음.

## 추가 기능 (11/17): 기준 경로 확인용

- `/mppi/reference_path` (nav_msgs/Path): MPPI가 따라가려는 앞쪽 8 m 기준 경로. RViz에서 Add → By topic으로 추가.
- 터미널 경고 `reference jump: waypoint A -> B`: 최근접 waypoint가 3 m 넘게 튀면 출력.
- `reference_sdf.local_search` (기본 false = 공식 코드 방식): true면 직전 위치 주변만 검색해서 벽 건너편 구간으로 튀지 않게 함.
  실행 중 전환: `ros2 param set /svg_mppi reference_sdf.local_search true`

## 추가 기능 (11/19)

### 1) 주행 중 파라미터 변경
`ros2 param set /svg_mppi <이름> <값>` 으로 주행 중에 바꿀 수 있음 (실수형은 `5.0`처럼 소수점 필요).

| 종류 | 예 | 반영 방식 |
|---|---|---|
| 노드 파라미터 | `reference_sdf.reference_speed_scale`, `reference_sdf.num_waypoints`, `reference_speed`, `constant_speed_mode`, `guide.*` | 다음 주기부터 즉시 |
| solver 파라미터 | `svg_mppi.lambda`, `svg_mppi.steer_cov`, `svg_mppi.sample_batch_num`, `common.prediction_step_size`, `common.q_dist` … | 새 solver 를 백그라운드에서 만든 뒤 제어 주기 사이에 교체 (solver 는 항상 1개, 교체 순간 웜스타트 초기화) |

```bash
ros2 param set /svg_mppi reference_sdf.reference_speed_scale 1.3   # 전체 속도 배율 바꾸기 (기본 1.5)
ros2 param set /svg_mppi svg_mppi.lambda 5.0                        # solver 재생성 로그: "new solver built ..."
```

### 2) 장애물 순서를 고려한 가이드 기준 경로 (`guide.*`, 12/06부터 기본 켬)

12/06 PP 구조에서 가이드 켬/끔을 같은 seed로 번갈아 비교(pf, 화면 없이): 연속 랩 장애물 3개(seed 14) 100 대 30, 5개(seed 7) 39 대 8, 1개(seed 7) 54 대 28. seed별 켬이 나음 19 / 못함 2 / 같음 7, 최고 랩은 비슷. 그래서 기본값을 켬으로 바꿈.

교수님 피드백(연속 장애물에서 SVG 선택 유도)에 대한 구현. 공식 solver 는 그대로이고 **기준 경로(reference SDF)만** 바꾼다.
1. 라이다 점 중 정적 지도(`/map`)의 벽에서 `guide.static_margin` 이상 떨어진 점 = 장애물 (0.1 m 격자, `guide.memory` 초 기억)
2. 레이스라인 기준 Frenet 좌표(s, d)로 바꿔 앞쪽 `guide.lookahead` m 안의 장애물 열 전체를 본다 (12/10 6 → 10 m, 라이다 `max_range` 6.5 → 10.5 m: 속도 1.5배에서 장애물을 일찍 보고 미리 감속. 1.5 에서 연속 랩 157.5 → 163.7, 계산 시간 그대로 p50 8.6 / p95 10.7 ms)
3. DP(동적 계획법)로 "각 장애물을 어느 쪽으로 지나갈지" 순서를 한 번에 정한다
   비용 = 레이스라인 이탈 + 가로 기울기 + 직전 계획과의 차이(좌/우가 매 주기 뒤집히지 않게) + 장애물/벽 여유
4. 그만큼 옆으로 옮긴 레이스라인으로 reference SDF 를 만든다 → SVG 의 guide 입자와 샘플이 그 방향 모드로 모인다

장애물이 없으면 원래 레이스라인을 그대로 쓴다 (= 공식과 같은 동작). 가이드는 기준 경로만 바꾸고 `/drive` 를 내지 않는다 (조향은 SVG-MPPI 궤적 위 PP 하나).
```bash
ros2 param set /svg_mppi guide.enable true
```
RViz: `/mppi/guide_path` (DP 결과), `/mppi/guide_obstacles` (인식한 장애물 점), `/mppi/reference_path`.
- 같은 칸이 스캔 3번 이상 보여야 장애물로 인정 (벽 오인식 방지), 라이다 점은 스캔 시각의 자세로 변환
- `guide.w_side`: 직전 계획과 반대쪽으로 같은 장애물을 지나가는 비용 (좌/우 결정이 주기마다 뒤집히지 않게)
- **좁은 틈 감속** (`guide.squeeze_*`, 12/06 추가, 기본 켬): DP 가 고른 경로가 장애물 옆을 지날 때 옆 여유(장애물 점 또는 벽까지)가 `squeeze_clear` 0.35 m 보다 작으면, 그곳 속도를 `squeeze_speed` 1.5 m/s x (여유 / 0.35) 로 제한(최소 `squeeze_min_speed` 0.8)하고 `squeeze_decel` 1.5 m/s² 로 미리 줄인다. 구간·좌표가 아니라 그 순간의 여유로만 정하는 일반 규칙. (12/10 부터 실제 속도 단위로 1.8 / 0.96 / 2.16 = 배율 1.2 때와 같은 제한, 아래 `real_units`)
- **스캔-지도 정합으로 가짜 장애물 거르기** (`guide.align_yaw` 0.25 rad / `align_xy` 0.3 m / `align_move` 0, 12/08 추가, 기본 켬): 라이다 점이 장애물인지 볼 때, 스캔 전체를 회전·이동 탐색 범위 안에서 지도 벽 경계(새 거리장 `StaticMap.edge`, 벽 안쪽도 경계까지 거리)에 가장 잘 맞는 보정을 찾는다(맞춤이 보정 없을 때보다 `align_gain` 0.85 배 이상 좋을 때만). 보정 전과 후 모두 벽에서 떨어진 점만 장애물로 남기고 위치는 보정 전 그대로 쓴다. `align_move` 1(점을 옮김)은 보정값이 매 스캔 0.2 m 씩 흔들려 진짜 장애물이 움직이고 좌/우 결정이 뒤집혀 21경우 134랩으로 나빠졌다. 구간·좌표와 무관한 일반 규칙. `align_yaw` 0 = 끔.
- **헤어핀 대책** (12/08 추가, 기본 켬): `guide.start_from_plan` 0.5 m — 차가 직전 계획에서 이 거리 안이면 DP 시작 오프셋을 차 위치 대신 직전 계획 위치로 둔다(차가 계획보다 뒤처질 때 max_slope 때문에 직전 쪽을 못 가 좌/우가 뒤집히던 문제). `guide.curv_alat` 4.0 m/s² — 옮긴 경로(|offset| > 0.1 m)에서 0.5 m 간격 세 점의 곡률 kappa 로 속도를 sqrt(curv_alat/kappa) 이하로 제한하고 `squeeze_decel` 로 미리 감속(단위는 `reference_speed_scale` 곱하기 전, 레이스라인 자체가 3.0). 21경우 3회씩: 연속 랩 평균 157.3 → 171, 10랩 완주 12 → 15/13/14, 장애물 5개 최고 랩 약 +0.5 s. 각각 0 = 끔. 구간·좌표와 무관한 일반 규칙. (12/10 부터 실제 단위 5.76 m/s² = 예전 4.0 x 1.2²)
- **속도 제한 단위** (`guide.real_units`, 12/10 추가, 기본 1): 1 이면 `squeeze_speed`·`squeeze_min_speed`·`squeeze_decel`·`curv_alat` 이 차의 실제 속도·가속도(배율과 무관). 0 이면 예전처럼 `reference_speed_scale` 곱하기 전 단위라 배율을 올리면 제한도 같이 커짐(1.7 에서 좁은 틈 2.55 m/s, 회피 경로 횡가속도 11.6 m/s²).
- **회피 후 복귀** (`guide.return_d` 0.2 m, 12/10 추가, 기본 켬): 장애물이 안 보여도 직전에 가이드 계획이 있었고 차가 레이스라인에서 `return_d` 보다 떨어져 있으면 장애물 없이 DP 를 계속 돌려, 돌아오는 길도 옮긴 경로(속도 제한 포함)로 간다. 끄면 장애물이 창에서 빠지는 순간 속도 명령이 레이스라인 속도로 뛰어(배율 1.7 에서 4.8 → 7.6 m/s) 차가 0.5~0.9 m 옆에 있는 채로 다음 커브 벽에 닿음(1.7 충돌 19회 중 7회). 1.7 에서 `real_units`·`return_d`·지도 16 m 를 함께 켜 21경우 57 → 91랩. 0 = 끔.
- **[12/10 추가, 기본 끔, 시험만]** `guide.avoid_speed` / `avoid_decel` (옮긴 경로 구간 속도 상한, 실제 단위): 1.7 + 4.5 m/s 에서 커브 안 제동으로 회전 충돌 7회 → 채택 안 함. `reference_sdf.grip_alat` / `grip_accel` / `grip_decel` (레이스라인 속도를 sqrt(grip_alat/|kappa|) 와 가속·감속 한계로 다시 계산, 곡률 문턱 없는 연속 식): 장애물 없이 7 m/s² = 9.02초 완주, 8 은 미끄러짐, 장애물이 있으면 7 도 21경우 58랩 → 채택 안 함. `guide.start_scans` / `start_speed` / `start_dist` (출발 직후 속도 상한, 12/09): 2회 검증에서 차이 없음 → 끔. 모두 0 = 끔.
- **[12/09 제거] 레이스라인 곡률 문턱 규칙** (`guide.max_curvature` 0.65: 급커브에서 가이드 쉼, 11/22~ / `guide.inside_kappa` 0.65: 급커브 안쪽 통과 금지, 12/09): 교수님 피드백(곡률 값에 의존하는 문턱은 주어진 트랙의 랩타임을 줄이기 위한 하드코딩으로 평가될 수 있고, 다른 트랙에도 일반화되는지가 중요)에 따라 코드와 설정에서 뺐다. 지금 가이드는 차량·장애물·벽 여유로만 정하는 규칙(`squeeze_*`, `curv_alat`, `start_from_plan`, `align_*`)만 쓴다.
- **출발 대기** (`guide.map_wait` 3.0 s, 12/09 추가, 기본 켬): 가이드를 켠 경우 가이드가 정적 지도로 기준 경로를 만든 뒤에 첫 주행 명령을 낸다(다른 입력이 준비된 뒤 최대 `map_wait` 초). 실행의 약 1/3 에서 `/map` 이 planner 준비 0~1.9 s 뒤에 와서 차가 가이드 없이 출발했고, 출발선 바로 뒤 장애물(seed 1234)에 30회 중 6회 충돌했다(지도가 제때 온 54회는 0회). 로그 "start held X s". 평가 3분과 랩타임은 차가 움직인 뒤부터 재므로 손해 없음. 0 = 안 기다림.
  - 급커브 안쪽 통과 금지(12/09 제거) + 출발 대기, 21경우 3회씩: 연속 랩 187/159/167 (평균 171) → 169/185/197 (평균 183.7), 10랩 완주 15/13/14 → 14/15/17, 계산 평균 9.0 ms / p95 10.7 ms.  - 원인 (디버그 덤프): 헤어핀 진입부 충돌은 장애물 생성기가 만든 폭 약 0.4 m 틈을 3.1 m/s로 지나가다 생김. 충돌 지도(반지름 0.15 부풀림)에서 차 중심이 지나갈 폭은 0.24 m
  - A/B (pf, 같은 seed 번갈아, 장애물 3개 14쌍 + 5개 7쌍): 연속 랩 125 → 148, 헤어핀 충돌 14 → 5회, 최고 랩 대부분 ±0.2 s
  - 함께 시험했지만 채택하지 않은 것: 회피 중 전체 감속 `guide.speed_scale` 0.7 (최고 랩 0.5~1.6 s 느려짐), `guide.wall_clear` 0.45 (50 → 35랩), 옮긴 경로 곡률 제한 `guide.max_path_curvature` 1.1 (효과 없음, 코드에 남아 있고 기본 0 = 끔)

### 3) 충돌 지도 부풀림 방식 (`local_costmap.inflation_mode`) — 기본값 circle 0.15 (11/19 변경)
- `circle` (기본): 방향과 무관하게 반지름 `local_costmap.circle_radius` = 0.15 m (시뮬 차 반폭 0.10 + 여유 0.05)로 부풀림
- `rigid` (공식): 판단 시점 차 방향의 차체 상자(앞 0.47 / 뒤 0.14 / 좌우 0.15)로 부풀림. 헤어핀처럼 예측 구간 안에서 크게 도는 곳에서는 통로가 실제보다 좁게 계산됨
- 근거 (장애물 4개, seed 2026/11/7/42/100, 각 240 s): rigid 28랩·충돌 34회 → circle 0.15 65랩·충돌 11회. 반지름 0.20/0.25/0.30 은 헤어핀 꼭짓점 장애물(seed 2026 2랩)에서 막힘
- 시작 로그에 `inflation=circle r=0.15` 로 표시. 시작할 때 정해짐 (주행 중 변경 아님)
- 실차로 옮길 때는 차 크기에 맞게 반지름을 다시 정할 것

### 3-1) 라이다 외톨이 점 제거 (`local_costmap.filter_isolated`, 기본 꺼짐)
충돌 지도에 넣기 전, 주변 `local_costmap.filter_radius`(기본 0.10 m) 안에 다른 스캔 점이 하나도 없는 점을 지운다.
벽·장애물은 빔이 촘촘해서 이웃 점이 있고, 먼지·반사 같은 허상 점은 대부분 혼자 떨어져 있다.
평가 때 "장애물 노이즈"(라이다 노이즈일 수 있음) 대비용. 효과는 학교 PC에서 `noise_sweep.sh`로 확인 예정.

### 4) 기본값 변경: `svg_mppi.lambda` 3.0 → 1.0
berlin 헤어핀(s≈24)에서 λ 3.0이면 좌회전(좁은 통로)과 막다른 주머니(넓은 공간) 샘플이 가중 평균에서 섞여 주머니로 감.
λ 1.0: 장애물 0 기준 44랩 주머니 진입 0회 (λ 3.0: 39랩 중 13회).

### 5) 진단 기록 (`debug.dump_dir`)
경로를 주면 조향이 급변하거나 충돌률이 급상승한 순간의 후보 궤적·guide·충돌 지도·기준 경로를 `flip_*.json` 으로 저장 (`svg_mppi_exp/analysis/flip_plot.py` 로 그림). 비우면 꺼짐.
`/mppi/guide_offset`: 가이드가 레이스라인에서 가장 많이 옮긴 거리 [m] (장애물 없으면 0).
