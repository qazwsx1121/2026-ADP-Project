# 8조 (Berlin) 최종 제출 — Biased-MPPI

| 이름 | GitHub 계정 | 맡은 일 (자세한 내용은 아래 [내부 조사가 요구되는 파일들]) |
|---|---|---|
| 지민혁 | qazwsx1121 | 통합·저장소 관리, 팀 파티클 필터, 실험·측정 도구, 설치·실행 스크립트, 학교 PC 검증 |
| 국소이 | soi23476 | 최종 주행 코드 Biased-MPPI (`biased_mppi`), GT 없는 최종 스택 통합과 출발 순간 처리, 파티클 필터 위치 시각 옵션 |
| 서병수 | byeongdsu | Biased-MPPI 랩타임 튜닝·안전 검증 (T 시리즈, 최종 설정 T17), GT 없는 오도메트리 `berlin_model_odom`·출발 `berlin_start`, MPCC 후보 (보관), MPPI → 강화학습 조사 (보관) |
| 이해담 | Daldami | 지도 기반 파티클 필터 초기화, 시계 점프 보정, 공식 설정 반영·주행 준비 스크립트, 그래프 플래너 (보관) |

- 저장소 (커밋 기록 포함): `/home/misys/2026-ADP-Project` (GitHub `qazwsx1121/2026-ADP-Project`, main)
- 이 문서는 저장소 맨 위의 `README.md` 이고, 설치하면 컨테이너의 `/home/misys/README.md` 가 됩니다. 팀 개발 안내(실험 방법, 작업 규칙)는 저장소의 `DEVELOP.md` 에 있습니다.
- 이 컨테이너의 `/home/misys` 제출물: `README.md`(이 문서), `install_final_demo.sh`, `git_commit_history.txt`, `final_demo.mp4`(데모 영상), 최종 발표 PDF(`*.pdf`, 슬라이드 노트 형식), `final_demo/`(실행 스크립트)

## 목차
1. [레이스 스택 사용법] — 컨테이너를 열고 명령 한 줄로 race stack, RViz, race_manager, 주행 코드를 띄우는 절차
2. [변경 사항들] — 수업 `misys:forza_full` 대비 고치거나 더한 파일·패키지
3. [내부 조사가 요구되는 파일들] — 팀원별 담당 파일, 커밋 기록 보는 법, 중간 결과물
4. [자체 평가 결과] — obs1/3/5 의 best lap time, highest lap count (`final_demo.mp4`)

---

## [레이스 스택 사용법]

ROS 명령을 몰라도 됩니다. **컨테이너 터미널 하나에서 명령 한 줄**이면 시뮬레이터, RViz, 위치 추정, race_manager(장애물·기록판), 주행 코드가 모두 뜨고 차가 출발합니다.
`source` 같은 준비 명령도 스크립트가 알아서 합니다.

### 1단계. 컨테이너 열기 (호스트 PC 터미널)
수업에서 `misys:forza_full` 컨테이너를 띄우던 방법과 같습니다. 이미지 이름만 `misys:final_demo` 입니다. 예:
```bash
xhost +local:        # 컨테이너가 화면(RViz, 기록판 창)을 띄울 수 있게 허용 (호스트에서 한 번)
docker run -it --rm --net=host --privileged \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  misys:final_demo bash
```
- 프롬프트가 `misys@...` 이면 준비 끝입니다. `root@...` 이면 `su - misys` 를 한 번 입력합니다.
- 주행 코드는 GPU 를 쓰지 않습니다 (CPU, OpenMP). 네트워크도 필요 없습니다.

### 2단계. 실행 (컨테이너 터미널, 명령 한 줄)
```bash
bash ~/final_demo/run_demo.sh 5          # 장애물 5개, seed 2026 (기본)
bash ~/final_demo/run_demo.sh 3 1234     # 장애물 3개, seed 1234
```
- 첫 번째 값: 장애물 수 `1`, `3`, `5` (장애물 없이 보려면 `0`)
- 두 번째 값 (생략 가능): race_manager seed. seed 가 같으면 장애물 배치가 같습니다. 평가 seed 가 있으면 여기에 넣습니다.
- 터미널에 아래 4줄이 차례로 나오고, 보통 **10~20초 안에 차가 출발**합니다.
  ```
  [1/4] 레이스 스택 시작 (시뮬레이터, RViz, 파티클 필터, GT 없는 오도메트리)...
  [2/4] 파티클 필터 초기 위치 = 공식 출발 자세 (Berlin start pose: x=6.082, y=-10.535, yaw=-1.729)
  [3/4] race_manager 시작 (장애물 5 개, seed 2026)
  [4/4] Biased-MPPI 주행 시작
  ```
  | 단계 | 하는 일 |
  |---|---|
  | 1/4 | F1Tenth Gym 시뮬레이터, RViz 창, 파티클 필터(위치 추정), GT 없는 오도메트리(`berlin_model_odom`)를 띄웁니다 (`stack_master berlin_sim_launch.xml` = `base_system_launch.xml map_name:=berlin pose_source:=pf use_ekf:=false`). EKF 는 띄우지 않습니다 |
  | 2/4 | `berlin_start` 가 파티클 필터의 처음 위치를 공식 출발 자세(설치된 `sim.yaml` 의 sx, sy, stheta)로 맞춥니다. 시뮬레이터의 정답 위치(GT)는 쓰지 않습니다. 끝나지 않으면 1/4 를 한 번 자동으로 다시 합니다 |
  | 3/4 | race_manager: 장애물을 놓고, 랩 기록을 재고, 기록판 창을 띄웁니다 |
  | 4/4 | 8조 주행 노드(Biased-MPPI)를 띄웁니다. 이때부터 차가 달립니다 |

### 3단계. 화면 보기
- **RViz 창**: Berlin 지도, 차, 라이다, 장애물이 보입니다.
- **race_manager 기록판 창**: 랩 수, 랩 시간, 충돌, driving session(충돌 없이 이어 달린 랩 묶음, 최대 10랩)이 실시간으로 나옵니다.
  평가 값은 **랩 수가 가장 많은 session 의 랩 수와 그 session 의 최고 랩 시간**입니다.
- 기록은 첫 결승선 통과부터 180초 동안 잽니다.

### 4단계. 충돌했을 때 다시 출발하기 (공식 규칙)
충돌하면 시뮬레이터가 차를 세웁니다. 이어서 달리게 하려면 RViz 에서 차를 옮깁니다.
1. RViz 위쪽 도구 막대의 **`2D Pose Estimate`** 버튼을 누릅니다.
2. 지도에서 **충돌한 곳보다 트랙을 따라 3 m 이상 뒤**(차가 지나온 쪽) 트랙 가운데를 마우스로 누른 채로,
3. **차가 달리던 방향으로 끌었다가** 놓습니다 (초록 화살표 = 차의 방향).
- 차와 파티클 필터가 그 자리로 함께 옮겨지고, 차가 다시 출발하면 새 session 이 시작됩니다 (기록판에 LIVE).
- 3 m 보다 덜 뒤로 옮기면 새 session 이 열리지 않습니다 (기록판에 LIVE 가 안 나오고, 로그 `race.log` 에 `no new session ... move the car back further`). 조금 더 뒤로 다시 옮기면 됩니다.
- 옮긴 곳부터 잰 첫 랩은 기록판에 PART 로 나오고, 공식 규칙대로 어느 session 에도 들어가지 않습니다.
- 참고: 결승선을 지나 3 m 안에서 충돌하면 공식 race_manager 가 새 session 을 열지 않습니다 (충돌 위치 s 에서 3 m 를 뺀 값이 0 보다 작아져, 어디로 옮겨도 `no new session`). 공식 채점기의 동작이며 우리 코드와는 관계없습니다.

### 5단계. 끝내기
- `run_demo.sh` 를 실행한 터미널에서 **`Ctrl+C`** 를 한 번 누릅니다. `종료 중...` 다음 몇 초 뒤 `로그와 결과: ...` 가 나오면 모두 꺼진 것입니다 (RViz, 기록판 창도 닫힘).
- 다른 장애물 수로 다시 보려면 2단계 명령을 다시 입력합니다. 이전 실행이 남아 있어도 스크립트가 먼저 정리합니다.

### 결과 파일
실행마다 `~/final_demo/logs/<날짜_시각>_o<장애물 수>_s<seed>/` 에 남습니다.
| 파일 | 내용 |
|---|---|
| `race_result/race_result_<시각>.json` | race_manager 공식 기록 (`sessions` 의 `lap_count`, `best_lap`) |
| `race_result/race_result_<시각>.png` | 기록판 그림 |
| `base.log`, `race.log`, `mppi.log` | 1/4·2/4 레이스 스택과 출발 자세(`berlin_start`), 3/4 race_manager, 4/4 주행 노드의 로그 |

### 문제가 생기면
| 증상 | 할 일 |
|---|---|
| RViz·기록판 창이 안 뜸 | 호스트에서 `xhost +local:` 를 했는지, 컨테이너를 `-e DISPLAY` 와 `-v /tmp/.X11-unix:/tmp/.X11-unix` 로 열었는지 확인 |
| `레이스 스택 시작 실패` 로 멈춤 | `Ctrl+C` 후 2단계 명령을 다시 입력 (로그: `base.log`) |
| 차가 출발하지 않음 | `mppi.log` 확인. `Ctrl+C` 후 다시 실행 |

### (참고) 스크립트 없이 손으로 띄우기: 터미널 3개
`run_demo.sh` 가 하는 일을 손으로 하는 방법입니다. 새 터미널은 호스트에서 `docker ps` 로 컨테이너 이름을 보고 `docker exec -it -u misys <컨테이너 이름> bash` 로 엽니다.
**새 터미널을 열 때마다** 먼저 아래 두 줄을 입력합니다 (ROS 명령을 쓰기 위한 준비).
```bash
source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
```
```bash
# 터미널 1: 시뮬레이터 + RViz + 파티클 필터 + GT 없는 오도메트리 (EKF 없음) + 공식 출발 자세로 PF 초기화(berlin_start)
ros2 launch stack_master berlin_sim_launch.xml

# 터미널 2: (터미널 1 에 'Berlin start pose' 가 나온 뒤) race_manager
cd ~/final_demo && ros2 launch race_manager race_manager_launch.xml map_name:=berlin num_obstacles:=5 seed:=2026

# 터미널 3: 주행 노드
ros2 launch biased_mppi biased_mppi_launch.xml
```
- 끝낼 때는 각 터미널에서 `Ctrl+C`.

### (참고) 설치: `install_final_demo.sh`
`misys:forza_full` 컨테이너에서 아래 한 줄로 `misys:final_demo` 와 같은 상태를 만듭니다 (root, misys 모두 가능).
```bash
bash /home/misys/install_final_demo.sh
```
1. 소스: `/home/misys/2026-ADP-Project` 가 있으면 그것을, 없으면 GitHub 에서 받습니다 (네트워크 없으면 받아 둔 저장소 사용).
2. 설치: `biased_mppi` 패키지, 팀 파티클 필터, 공식 평가 설정(교수님 12/11 배포본), `~/final_demo/`, 이 README, 데모 영상 `~/final_demo.mp4`, 최종 발표 PDF(저장소 `final_demo/*.pdf` → `~/`), 커밋 기록 `~/git_commit_history.txt`. 바꾸기 전 파일은 `~/forza_ws/backup_final_demo_<시각>/` 에 보관합니다.
3. `colcon build` (바뀐 패키지만) 후 설치를 확인합니다. 끝에 `==== [install] 완료 ====` 가 나오면 2단계부터 하면 됩니다.

---

## [변경 사항들]

수업 race stack(`~/forza_ws/race_stack`, `misys:forza_full`) 대비 바뀐 것 전부입니다. F1Tenth Gym 시뮬레이터와 race_manager 코드는 고치지 않았습니다.

### 1. 새 패키지 `biased_mppi` (주행 코드: 플래너 겸 컨트롤러 1개)
- 위치: `race_stack/biased_mppi/` (원본: 저장소 `biased_mppi/`). 노드 `biased_mppi_node`, 실행 `biased_mppi_launch.xml`, 설정 `config/biased_mppi.yaml`
- 최종 설정: 서병수의 튜닝 T17 (저장소 `exp_tools/results/1213_biased_byeongdsu/configs/T17_k2000.yaml`). 국소이의 실험 B59 (B46 + 보이는 레이스라인 길이에 따른 속도 상한 `vis_decel` + 샘플 2000) 에서 세 값을 바꿨습니다.
  **후진을 끔** (`vehicle.min_speed` -0.4 → 0.0), 조향한 호를 따라 막히지 않은 거리로 정하는 예측 속도 상한 √(2 · `brake_decel` · (거리 − 0.3)) 의 `mppi.brake_decel` 6.0 → 8.0,
  차체 충돌 원 반지름 `vehicle.collision_radius` 0.17 → 0.16 m (차 폭의 절반 0.155 m)
- 입력 `/scan`, `/car_state/odom`(파티클 필터 위치), `/global_waypoints_scaled`(레이스라인) → 출력 `/drive` (조향, 속도)
- 알고리즘: Trevisan & Alonso-Mora, "Biased-MPPI" (IEEE RA-L 2024) 의 공식 구현(tud-amr/mppi_torch, simple 모드)을 C++ 로 옮김.
  매 주기(40 Hz) 조향·속도 입력열 샘플을 차량 모델로 예측하고, 비용(충돌, 벽·장애물 여유, 레이스라인 거리, 속도)으로 가중 평균해 하나의 명령을 냅니다.
- 보조 제어기(prior): 레이스라인을 옆으로 옮긴 선의 Pure Pursuit, Follow-the-Gap, 멈춘 채 조향을 꺾는 동작.
  이것들은 **MPPI 샘플 후보만 만들고 `/drive` 를 내지 않습니다.** 어떤 후보든 MPPI 비용으로 평가해 섞은 결과 하나만 나가므로 MUX 가 아닙니다.
- **후진 없음** (교수님 12/13 공지 "차량 스스로 자동 후진 불가"): 속도 하한 `vehicle.min_speed` 가 0.0 이라 모든 샘플 속도와 최종 `/drive` 속도 명령이 0 이상입니다
  (`biased_mppi_node.cpp` 에서 샘플을 `[min_speed, max_speed]` 로 자르고, 명령은 그 샘플들의 가중 평균). 설정에 남은 `priors.reverse_times` 후보도 속도가 0 으로 잘려 "멈춘 채 조향을 꺾는 후보"가 됩니다.
  충돌 후 다시 출발할 때는 사람이 RViz 로 차를 옮깁니다 (공식 규칙, 위 4단계).
- 장애물은 매 주기 라이다 점으로만 봅니다. 트랙 구간·좌표·웨이포인트 번호별로 따로 정한 값은 없습니다.

### 2. 파티클 필터 (수업 `particle_filter` 패키지의 파일 1개를 고침)
- `race_stack/particle_filter/particle_filter/particle_filter.py` (원본 대비 diff: 저장소 `race_stack_changes/particle_filter.diff`)
- 오도메트리 이동량을 위치 차이 대신 오도메트리 속도 × 메시지 간격으로 계산, 시스템 시계 점프와 오도메트리 멈춤 대응 (지민혁, 11/24).
  입력 `/early_fusion/odom` 은 처음에는 수업 EKF 가 냈고, 최종 스택에서는 EKF 대신 아래 3절의 `berlin_model_odom` 이 냅니다
- 내보내는 위치의 시각(stamp) 옵션 `pose_stamp` (국소이, 12/09). 최종은 기본값 `publish` (원본 동작, 12/12 비교 결과: 저장소 `race_stack_changes/README.md`)
- 고친 함수마다 담당자 주석, 나머지 함수는 원본 그대로

### 3. GT 없는 오도메트리와 출발 (수업 `stack_master` 등에 파일 추가·수정, 원본: 저장소 `race_stack_changes/`)
수업 기본 EKF 는 `/car_state/odom_GT` 의 속도를 입력으로 써서, EKF 를 끄고 GT 없이 속도를 구하는 노드로 바꿨습니다 (자세한 설명은 아래 [GT 사용 여부]).
| race stack 안의 파일 | 바꾼 내용 | 담당 |
|---|---|---|
| `stack_master/launch/berlin_sim_launch.xml` (새 파일) | `base_system_launch.xml`(pose_source pf, `use_ekf:=false`) + `berlin_model_odom` + `berlin_start` 를 한 번에 띄움 | 서병수 (MPCC 용으로 작성), 국소이 (최종 스택에 넣음) |
| `stack_master/stack_master/berlin_model_odom.py` (새 파일) | EKF 대신 `/early_fusion/odom`: 우리 `/drive` 속도 명령을 시뮬레이터 속도 제어기 모델에 넣어 속도, IMU 각속도로 방향 변화 | 서병수 (모델), 국소이 (출발 순간 처리: 출발 감지, 명령이 늦을 때 IMU 가속도, 튀는 값 자르기) |
| `stack_master/stack_master/berlin_start.py` (새 파일) | 파티클 필터의 처음 위치를 공식 출발 자세(`sim.yaml` 의 sx, sy, stheta)로 맞춤 | 서병수 |
| `stack_master/setup.py`, `stack_master/package.xml` | 위 두 노드 등록, 의존성 | 서병수, 국소이 |
| `stack_master/launch/base_system_launch.xml`, `utilities/nodes/frenet_odom_republisher/launch/frenet_odom_republisher_launch.xml`, `state_estimation/launch/ekf_launch.py` | 인자 `use_ekf`(기본 true = 원래 동작), `ekf_odom_topic` 추가. `use_ekf:=false` 면 EKF 를 띄우지 않음 | 서병수 (MPCC 용으로 작성), 국소이 (최종 스택에 넣음) |
- 서병수가 12/10 MPCC 후보용으로 만든 파일(저장소 `archive/mpcc/berlin_mpcc/race_stack/`)을 12/13 같은 주행 노드로 시험했고 (PR #40, #42),
  국소이가 출발 순간 처리를 더해 최종 스택으로 넣었습니다 (PR #43, 12/14). 검증: 서병수 92회 (PR #44, 저장소 `exp_tools/results/1213_biased_byeongdsu/P43_verify.md`)

### 4. 공식 평가 설정 (교수님 12/11 배포본을 그대로 넣음, 우리가 고친 것 아님)
- `stack_master/config/SIM/sim.yaml` (출발 자세), `utilities/nodes/race_manager/` 의 `scorer.py`, `obstacle_spawner.py`, `report.py`, `config/race_manager_params.yaml` (session 채점)
- 원본: 저장소 `final_setting/`

### 5. 실행 스크립트 (race stack 밖, `/home/misys/final_demo/`)
- `run_demo.sh`: 위 [레이스 스택 사용법]의 한 줄 실행
- `init_pf_pose.py`: 파티클 필터 처음 위치를 지도 좌표로 맞추는 도구 (수동 재출발용으로 남김. 데모 출발은 `berlin_start` 가 함). 저장소 `final_demo/init_pf_pose.py` 로, 실험용 원본(`exp_tools/tools/init_pf_pose.py`)에서 GT 모드(`--source gt`, `/car_state/odom_GT` 구독)를 뺀 사본입니다

### GT 사용 여부
- 주행 노드(`biased_mppi`)와 파티클 필터는 GT 위치(`/car_state/odom_GT` 의 위치·방향, GT TF, 장애물 정답 위치)를 쓰지 않습니다. 차 위치는 파티클 필터(`pose_source:=pf`)만 씁니다.
- 주행 노드가 쓰는 TF 는 라이다 → 차체(`laser` → `base_link`) 장착 위치뿐입니다. 장애물은 라이다 점으로만 봅니다.
- 수업 기본 EKF(`state_estimation/config/ekf_sim.yaml`)는 `/car_state/odom_GT` 의 속도(vx, vy)를 입력으로 씁니다. 그래서 **EKF 를 띄우지 않습니다**
  (`berlin_sim_launch.xml` 이 `use_ekf:=false` 로 띄움, 서병수).
  대신 `stack_master/berlin_model_odom.py` 가 `/early_fusion/odom` 을 냅니다: 우리 `/drive` 속도 명령을 시뮬레이터 속도 제어기 모델에 넣어 속도를 계산하고,
  방향 변화는 IMU 각속도로 계산합니다. 입력은 `/drive` 와 IMU 뿐이고 GT 토픽은 구독하지 않습니다 (서병수).
  출발 순간 처리 (국소이): IMU 가속도로 차가 실제로 출발했는지 확인한 뒤에 속도를 올리고, 명령이 늦게 도착하면 그동안은 IMU 가속도로 속도를 계산합니다
  (시뮬레이터가 첫 명령을 늦게 받으면 파티클 필터가 틀어져 0랩으로 끝나던 문제).
- 출발 위치도 GT 가 아니라 공식 출발 자세(`sim.yaml`)입니다 (`berlin_start`).
- 이 방식은 서병수가 먼저 같은 주행 노드로 시험했습니다 (IMU 노이즈 팀 값의 2배, T17 장애물 5개 seed 41 ~ 60 에서 18/20 완주, B59 도 18/20. 방법·결과: `exp_tools/results/1213_biased_byeongdsu/gtfree_odom/`).
- `/car_state/odom_GT` 를 쓰는 것은 race_manager(공식 채점)뿐입니다. 주행 중 `ros2 topic info -v /car_state/odom_GT` 로 확인할 수 있습니다.

---

## [내부 조사가 요구되는 파일들]

조사 폴더: **`/home/misys/2026-ADP-Project`** (`.git` 포함, 커밋 기록 = `/home/misys/git_commit_history.txt`)
- race stack 안의 설치본(`race_stack/biased_mppi` 등)은 이 저장소에서 복사한 것이라 기록은 저장소에서 봅니다.
- 팀원별 커밋: `cd /home/misys/2026-ADP-Project && git log --stat --author="이름"` (예: `--author="이해담"`).
  저장소의 `.mailmap` 이 GitHub 계정을 팀원 이름으로 바꿔 보여 줍니다 (qazwsx1121 = 지민혁, soi23476 = 국소이, byeongdsu = 서병수, Daldami = 이해담).
- 한 파일 안에서 함수마다 담당자가 다르면 함수 위에 `abc 함수는 홍길동 담당` 주석을 달았습니다.
- 작업 기간: 11/19 ~ 12/14, PR 51개 (12/14 기준), 각자 자기 계정으로 커밋. PR 은 Create a merge commit 으로 합쳐서 작성자의 커밋이 그대로 남아 있습니다.

### 팀원별 요약 (`git log --stat --author="이름"` 의 파일을 지금 경로로 정리)
| 팀원 | 최종 코드·제출물 | 실험·검증 기록 | 중간 결과물 (최종 코드 아님) |
|---|---|---|---|
| 지민혁 | 팀 파티클 필터 `race_stack_changes/particle_filter/` (속도 기반 이동량, 시계 점프·EKF 멈춤 대응), `init_pf_pose.py` 의 발행·확인·재시도, `install_final_demo.sh`, `final_demo/` (한 줄 실행), 제출 README `README.md`, `apply_to_pc.sh`, `.mailmap` | `exp_tools/tools/` 의 평가 방식 실험 도구 (`run_exp.sh`, `run_cases.sh`, `exp_monitor.py`, 노이즈 노드 3개, 학습 `tune*.py`), `exp_tools/results/1212_final/`, `1213_final/` | `archive/svg_mppi/`: 11/19 ~ 12/10 팀 주행 코드였던 SVG-MPPI 의 ROS 2 연결 노드 `svg_mppi/src/svg_mppi_node.cpp` 전체 (2073줄: 공식 ROS 1 노드 3개 이식, 가이드 경로 DP, 주행 중 파라미터 변경, 좁은 틈 감속, Pure Pursuit 컨트롤러), 공식 코드에 더한 `steer_rate_cost`, 튜닝·학습, 헤어핀 가이드. `archive/mpcc/` 일부 (장애물 쌍 검사 `weave_pairs`) |
| 국소이 | `biased_mppi/` 주행 노드 전체와 설정 (B0 ~ B59, 기본값 T17 반영), GT 없는 최종 스택 `race_stack_changes/stack_master/` 등 통합과 `berlin_model_odom.py` 의 출발 순간 처리 (PR #43), `final_demo/init_pf_pose.py` (GT 모드를 뺀 사본), 파티클 필터 `pose_stamp` 옵션 | `exp_tools/results/1210_biased/`, `1211_biased/`, `exp_tools/configs/exp1211/`, `exp_tools/results/biased_seeds_soi/` (B46, B59, T17·B59 330 seed), 학습 도구 `learn_grid.py`, `learn_log.py`, `speed_sweep.py` | `archive/svg_mppi/` 일부 (SVG-MPPI 노드 개선과 학습 결과) |
| 서병수 | `biased_mppi/config/biased_mppi.yaml` 의 최종 값 T17 (B59 에서 `brake_decel` 8.0, `collision_radius` 0.16, 후진 끔), GT 없는 오도메트리 `berlin_model_odom.py`·출발 `berlin_start.py`·`berlin_sim_launch.xml`·EKF 끄는 launch 인자 (12/10 MPCC 용으로 작성, 원본 `archive/mpcc/berlin_mpcc/race_stack/`) | `exp_tools/results/1213_biased_byeongdsu/` (Biased-MPPI 튜닝 B54 → T17, 실패 원인 분석, 공식 세션·재출발 시험 도구, GT 없는 오도메트리 시험 `gtfree_odom/`, 최종 스택 검증 `P43_verify.md`) | `archive/mpcc/` (MPCC 후보), `archive/members/byeongdsu/` (MPPI → End-to-End SAC → Residual SAC) |
| 이해담 | `init_pf_pose.py` 의 지도 좌표 초기화, `biased_mppi/src/pose_stamp_clock.hpp` (시계 점프 때 위치 나이 계산), 공식 설정 `final_setting/` 반영, `prepare-b46-run.sh` (`run_demo.sh` 의 실행 순서 원본) | 지도 기준 PF 초기화 시험 (12/02, `archive/svg_mppi/docs/berlin_improvement_log.md` 4절: 지정 좌표와 PF 추정 위치 차이 0.21 m, 출발 확인), 시계 점프 재현 시험 (12/06 `9df3706`: 위치 외삽 400 ms → 18.54 ms, 정리 `archive/members/daldami/pose_clock_fix/README.md`), 그래프 플래너 평가 코드 `run_evaluation.py`·수동 출발 세션과 12/09 학교 PC 주행 기록 (7.0 m/s, 180초 무충돌 8랩, 최고 17.880 s, `archive/members/daldami/graph_planner/README.md`), `exp_tools/results/1214_biased_daldami/` (개인 PC Biased-MPPI 검증 12/12 ~ 12/13: B46 장애물 1·3·5 × 시드 3개 7/9 + 재시험, B59NR 대 T17 같은 10시드 10/10 대 9/10, GT 없는 T17 6/6, 공식 JSON 대조표, PR #51) | `archive/members/daldami/` (그래프 플래너, 시계 점프 보정 원본) |

### 폴더 이름이 바뀐 기록 (`git_commit_history.txt` 에 옛 경로가 나오는 이유)
12/10 ~ 12/14 에 최종 코드(Biased-MPPI)와 보관용 결과물을 나누면서 폴더를 옮겼습니다. 옮기기만 한 커밋이라 내용은 그대로이고, 그 전 커밋에는 옛 경로가 나옵니다.
| 옛 경로 | 지금 경로 | 옮긴 커밋 |
|---|---|---|
| `svg_mppi_exp/` | `exp_tools/` | `46b4839` (12/10) |
| `svg_mppi/`, `proj-svg_mppi/`, `docs/`, `학교PC_*.md` | `archive/svg_mppi/` | `b10fe79` (12/10) |
| `Graph-Planner/`, 맨 위의 `pose_stamp_clock.hpp`, `svg_mppi_node.cpp` (이해담) | `archive/members/daldami/graph_planner/`, `pose_clock_fix/` | `285378b`, `44b5f25` (12/10) |
| `members/byeongdsu/` (서병수 조사) | `archive/members/byeongdsu/` | `44b5f25` (12/10) |
| `members/byeongdsu/berlin_mpcc/` → `berlin_mpcc/` | `archive/mpcc/berlin_mpcc/` | `2c21b0a` (12/10), `84ffa41` (12/12) |
| `exp_tools/results/1211_mpcc/`, `1212_mpcc/` | `archive/mpcc/results/` | `84ffa41` (12/12) |
| `B46 실험결과.md` | `B46 실험결과(finalsetting 적용 전).md` → 아래 줄 | `a76a454` (12/12) |
| 맨 위의 `README.md` (팀 개발 안내), `final_demo/README.md` (제출 문서) | `DEVELOP.md`, 맨 위의 `README.md` | 12/14 README 위치 변경 커밋 (PR #50) |
| 맨 위의 `B46 실험결과(finalsetting 적용 전).md`, `B59 실험결과(finalsetting 적용 후).md`, `1214_T17결과.md`, `1214_B59결과.md` (국소이) | `exp_tools/results/biased_seeds_soi/` | 12/14 저장소 정리 커밋 (`git log --follow` 로 이전 기록 확인) |

### 최종 코드 (설치되어 주행·실행에 쓰는 것)
| 파일·폴더 | 담당 | 내용 |
|---|---|---|
| `biased_mppi/` (`src/biased_mppi_node.cpp`, `config/biased_mppi.yaml`, `launch/`) | 국소이 | Biased-MPPI 주행 노드 전체. 12/10 SVG-MPPI 대체 후 B0 ~ B59 실험 (12/12 B59 채택, 12/13 최종 값은 바로 아래 T17) |
| `biased_mppi/config/biased_mppi.yaml` 의 최종 값 (T17) | 국소이 (B59 까지의 값), 서병수 (T17: `brake_decel`, `collision_radius`, `min_speed`. 저장소 반영 커밋은 지민혁) | 12/13 후진 끄기 (`min_speed` 0.0, 교수님 공지). 비교: 서병수 seed 41 ~ 60 `exp_tools/results/1213_biased_byeongdsu/`, 학교 PC 21경우 `exp_tools/results/1213_final/` |
| `biased_mppi/src/pose_stamp_clock.hpp` | 이해담 | 시스템 시계 점프 때 위치 나이 계산 (12/06, 국소이가 노드에 넣음) |
| `race_stack_changes/particle_filter/.../particle_filter.py` | 지민혁, 국소이 | 팀 파티클 필터 (함수별 담당 주석) |
| `race_stack_changes/stack_master/stack_master/berlin_model_odom.py` | 서병수 (모델), 국소이 (출발 순간 처리, 후진 표현) | EKF 대신 GT 없이 `/early_fusion/odom` 을 냄 ([변경 사항들] 3절). 함수별 담당 주석 |
| `race_stack_changes/stack_master/stack_master/berlin_start.py`, `stack_master/launch/berlin_sim_launch.xml` | 서병수 (국소이가 최종 스택에 넣음) | 공식 출발 자세로 PF 초기화, GT 없는 스택 시작 |
| `race_stack_changes/` 의 `base_system_launch.xml`, `frenet_odom_republisher_launch.xml`, `ekf_launch.py`, `setup.py`, `package.xml` | 서병수 (국소이가 최종 스택에 넣음) | `use_ekf`, `ekf_odom_topic` 인자, 노드 등록 |
| `final_demo/init_pf_pose.py` | 이해담, 지민혁 (GT 모드를 뺀 데모용 사본: 국소이) | `~/final_demo/` 에 설치되는 수동 재출발 도구 (지도 좌표만). 한 줄 실행(`run_demo.sh`)은 이 파일을 쓰지 않음 |
| `install_final_demo.sh`, `final_demo/run_demo.sh` | 지민혁 | 설치, 한 줄 실행 (순서·재시도는 이해담의 `prepare-b46-run.sh` 를 옮김) |
| `final_setting/` | (교수님 배포본) | 이해담이 저장소에 반영. 우리 기여 아님 |

### 제출 문서·저장소 관리 (주행 코드 아님)
| 파일 | 담당 | 내용 |
|---|---|---|
| `README.md` (이 문서) | 지민혁 (일부 국소이) | 제출 문서 (12/14 까지 `final_demo/README.md`) |
| `DEVELOP.md` | 지민혁 (일부 국소이, 이해담) | 팀 개발 안내 (12/14 까지 맨 위의 `README.md`) |
| `.mailmap` | 지민혁 | `git log` 등에 GitHub 계정 대신 팀원 이름이 나오게 함 |

### 실험·측정 도구 (주행 코드 아님, 설치하지 않음)
`exp_tools/` 는 평가 방식(장애물 1/3/5, IMU/odom 노이즈, 10랩·180초)으로 후보를 같은 조건에서 비교하려고 만든 도구와 실험 기록입니다. 주행에는 쓰지 않아 [변경 사항들]에는 넣지 않았습니다.
| 파일·폴더 | 담당 |
|---|---|
| `exp_tools/tools/run_exp.sh`, `run_cases.sh`, `exp_monitor.py`, `odom_imu_noise.py`, `obstacle_noise.py`, `scan_noise.py`, `tune.py`, `tune_eval.py`, `param_scheduler.py` 등 | 지민혁 (`run_exp.sh` 의 지도 좌표 초기화 부분 이해담, Biased 모드·가이드 기록·`odom=model` (GT 없는 스택으로 실행) 부분 국소이) |
| `exp_tools/tools/init_pf_pose.py` | 이해담, 지민혁 (지도 좌표 방식 이해담, 발행·확인·재시도 지민혁). `run_exp.sh` 가 실험 시작 때 파티클 필터 처음 위치를 맞추는 데 씀 |
| `prepare-b46-run.sh` (저장소 맨 위) | 이해담 (WSL 에서 `docker exec` 로 공식 설정 주행 준비: 기본 스택·PF 초기화·race_manager. `run_demo.sh` 실행 순서의 원본이며 설치하지 않음) |
| `exp_tools/tools/learn_grid.py`, `learn_log.py`, `speed_sweep.py`, `exp_tools/analysis/robust_summary.py`, `near_miss.py` | 국소이 |
| `exp_tools/results/1210_biased/`, `1211_biased/`, `exp_tools/configs/exp1211/` | 국소이 (Biased-MPPI 실험 기록, B0 ~ B59) |
| `exp_tools/results/biased_seeds_soi/` | 국소이 (seed별 결과: B46, B59, 최종 후보 T17·B59 같은 330 seed 비교) |
| `exp_tools/results/1213_biased_byeongdsu/` (설정 `configs/`, 도구 `tools/`, 원본 `results.tsv`) | 서병수 (Biased-MPPI 랩타임 튜닝 B54 → T17, 실패 원인 분석, 공식 세션·재출발 시험, GT 없는 오도메트리 `gtfree_odom/`, 최종 스택 검증 92회 `P43_verify.md`) |
| `exp_tools/results/1212_final/` | 지민혁 (PF 위치 시각 비교, 후진 끄기 비교, 충돌 후 재출발 시험) |
| `exp_tools/results/1214_biased_daldami/` | 이해담 (개인 PC Biased-MPPI 검증: B46 미완주 사례, B59NR 대 T17 같은 시드 비교, GT 없는 T17 6회, PR #51) |
| `exp_tools/results/1213_final/` | 지민혁 (후진 끈 최종 후보 학교 PC 21경우 비교, 데모 영상 공식 기록, GT 없는 스택 학교 PC 시험) |
| `exp_tools/pylib/` | 외부 라이브러리 사본 (numpy, optuna, tqdm). 우리 코드 아님 |

### 중간 결과물 (최종 코드 아님, 팀 합의로 기록 보관)
| 폴더 | 담당 | 내용 |
|---|---|---|
| `archive/svg_mppi/` | 지민혁, 국소이 | 11/19 ~ 12/10 SVG-MPPI (공식 번들 + 튜닝, 헤어핀 가이드, 학습). 12/10 회의에서 중단. ROS 2 연결 노드 `svg_mppi_node.cpp` 와 설정은 지민혁 (지금 내용 전부, 파일 맨 위 담당 주석), 국소이는 노드 수정 (12/07 시계 점프 수정 반영, 12/08 ~ 12/09 실험 C1 ~ C28, 커밋 기록)과 학습 결과 |
| `archive/mpcc/` | 서병수 (개선 일부 지민혁) | 12/10 ~ 12/12 MPCC 후보. 장애물 5개 랩당 실패 9~13% 로 Biased-MPPI 채택 |
| `archive/members/byeongdsu/` | 서병수 | MPPI → End-to-End SAC → Residual SAC 조사 |
| `archive/members/daldami/` | 이해담 | 그래프 플래너 기준선, 시계 점프 위치 보정 |

### 큰 커밋에 대한 설명 (단일 커밋으로 보일 수 있는 것)
| 커밋 | 설명 |
|---|---|
| `1ad0fb1` (11/19, 지민혁, 파일 2057개) | 저장소를 만든 날 그 전까지 PC 에서 하던 SVG-MPPI 작업을 처음 올린 커밋. 파일 대부분은 수업 공식 SVG-MPPI 코드(`proj-svg_mppi`, 191개)와 외부 라이브러리 사본(`pylib`, 1774개). 이후 작업은 모두 나눠 커밋 |
| `434c7eb` (12/12, 국소이) | PR 을 합칠 때 B46 실험 커밋 6개를 하나로 합친(squash) 커밋. 원래 커밋 6개(`b588a6c` ~ `df4701d`, 12/11 ~ 12/12)를 `c2bc3d7` 로 기록에 다시 연결 (파일 변경 없음) |
| `4792e24`, `2146047`, `fc661e6`, `1b0637d` (12/10, 서병수) | 서병수가 개인 저장소에서 하던 MPCC 와 MPPI → 강화학습 작업을 팀 저장소로 옮겨 올린 커밋. 이후 MPCC 개선(v14 ~ v32, 재출발 대응)은 버전마다 따로 커밋 |
| `8f38e6f` (12/12, 이해담) | 교수님 공식 설정 파일 5개(배포본 그대로)와 주행 준비 스크립트 `prepare-b46-run.sh`. 이해담의 작업은 이 스크립트와 `f010a54`(지도 기반 PF 초기화), `9df3706`(시계 점프 보정), `2dfb046`(그래프 플래너) |

---

## [자체 평가 결과]

`final_demo.mp4` 에 담은 실행의 race_manager 공식 기록입니다. 최종 코드(Biased-MPPI T17, GT 없는 오도메트리, EKF 없음)를 이 README 대로 설치하고
한 줄 실행(`bash ~/final_demo/run_demo.sh <장애물 수> <seed>`)으로 공식 설정(교수님 배포 `sim.yaml` 출발 자세, session 채점, 180초 또는 session 10랩)에서 돌렸습니다.
best lap time 은 랩 수가 가장 많은 session(highest lap count) 안에서 나온 최고 랩 시간입니다.

| 항목 | 값 |
|---|---|
| obs1_best_lap_time | 9.391 s |
| obs1_highest_lap_count | 10 |
| obs3_best_lap_time | 9.619 s |
| obs3_highest_lap_count | 10 |
| obs5_best_lap_time | 9.681 s |
| obs5_highest_lap_count | 10 |

| 영상 순서 | 장애물 | seed | 실행 명령 | 영상 안 시각 (계측 시작 ~ 10랩 끝) | 충돌 | 공식 기록 파일 (저장소 `exp_tools/results/1213_final/demo_1214/`) |
|---|---|---|---|---|---|---|
| 1 | 1 | 31 | `bash ~/final_demo/run_demo.sh 1 31` | 0:03 ~ 1:39 | 0 | `o1_s31_race_result_20261214_144513.json` (`.png`) |
| 2 | 3 | 31 | `bash ~/final_demo/run_demo.sh 3 31` | 1:44 ~ 3:23 | 0 | `o3_s31_race_result_20261214_145125.json` (`.png`) |
| 3 | 5 | 512 | `bash ~/final_demo/run_demo.sh 5 512` | 3:28 ~ 5:10 | 0 | `o5_s512_race_result_20261214_144916.json` (`.png`) |

- 영상: `/home/misys/final_demo.mp4` (5분 12초, 장애물 1, 3, 5 개 순서로 이어 붙임. 왼쪽 race_manager 기록판, 오른쪽 RViz). 2026-12-14 학교 PC, main(PR #47)을 `install_final_demo.sh` 로 설치한 상태
- 세 주행 모두 첫 session 에서 10랩을 채워 session 이 끝났습니다 (기록판 "SESSION 1 ENDED 10 laps"). 그래서 highest lap count 는 10 이고 best lap 은 그 session 안의 값입니다.
- 경우마다 한 번씩 돌렸습니다. 장애물 3개 seed 31 은 첫 녹화의 화면 배치(기록판 창 크기)가 잘못 찍혀 한 번 더 돌려 넣었습니다 (첫 녹화도 10랩 무충돌, 최고 랩 9.72 s).
  같은 날 녹화 전에 같은 세 경우를 돌린 결과도 모두 10랩 무충돌이었습니다 (최고 랩 9.39 / 9.63 / 9.68 s).
- 참고 (개발 중 측정, 최종 스택과 같은 GT 없는 오도메트리):
  - 학교 PC 한 줄 실행 21경우 (장애물 1 / 3 / 5 개 × seed 8, 31, 64, 256, 512, 777, 1234, 경우마다 1회): 21/21 첫 session 10랩 무충돌, 최고 랩 평균 9.448 / 9.643 / 9.804 s
    (출발 순간 처리를 같은 방식으로 넣은 지민혁 시험판, 12/13 밤. 표: `exp_tools/results/1213_final/README.md` 5절)
  - 서병수 PR #43 스택 검증 (실험 도구, IMU/odom 노이즈 켬, 180초 또는 10랩, 어려운 seed 위주 92회): 79/92 완주 (10랩, 충돌 0) (`exp_tools/results/1213_biased_byeongdsu/P43_verify.md`)
