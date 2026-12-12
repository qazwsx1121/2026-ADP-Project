# 8조 (Berlin) 최종 제출 — Biased-MPPI

| 이름 | GitHub 계정 | 맡은 일 (자세한 내용은 아래 [내부 조사가 요구되는 파일들]) |
|---|---|---|
| 지민혁 | qazwsx1121 | 통합·저장소 관리, 팀 파티클 필터, 실험·측정 도구, 설치·실행 스크립트 |
| 국소이 | soi23476 | 최종 주행 코드 Biased-MPPI (`biased_mppi`), 파티클 필터 위치 시각 옵션 |
| 서병수 | byeongdsu | MPCC 후보 (보관), MPPI → 강화학습 조사 (보관) |
| 이해담 | Daldami | 지도 기반 파티클 필터 초기화, 시계 점프 보정, 공식 설정 반영·주행 준비 스크립트, 그래프 플래너 (보관) |

- 저장소 (커밋 기록 포함): `/home/misys/2026-ADP-Project` (GitHub `qazwsx1121/2026-ADP-Project`, main)
- 이 컨테이너의 `/home/misys` 제출물: `README.md`(이 문서), `install_final_demo.sh`, `git_commit_history.txt`, `final_demo/`(실행 스크립트)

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
  [1/4] 레이스 스택 시작 (시뮬레이터, RViz, 파티클 필터)...
  [2/4] 파티클 필터 초기 위치 = 공식 출발 자세 (x 6.082, y -10.535, yaw -1.7291)
  [3/4] race_manager 시작 (장애물 5 개, seed 2026)
  [4/4] Biased-MPPI 주행 시작
  ```
  | 단계 | 하는 일 |
  |---|---|
  | 1/4 | F1Tenth Gym 시뮬레이터, RViz 창, 파티클 필터(위치 추정)를 띄웁니다 (`stack_master base_system_launch.xml map_name:=berlin pose_source:=pf`) |
  | 2/4 | 파티클 필터의 처음 위치를 공식 출발 자세(설치된 `sim.yaml` 의 sx, sy, stheta)로 맞춥니다. 시뮬레이터의 정답 위치(GT)는 쓰지 않습니다. 끝나지 않으면 1/4 를 한 번 자동으로 다시 합니다 |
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
| `base.log`, `init_pose.log`, `race.log`, `mppi.log` | 1/4 ~ 4/4 단계 각각의 로그 |

### 문제가 생기면
| 증상 | 할 일 |
|---|---|
| RViz·기록판 창이 안 뜸 | 호스트에서 `xhost +local:` 를 했는지, 컨테이너를 `-e DISPLAY` 와 `-v /tmp/.X11-unix:/tmp/.X11-unix` 로 열었는지 확인 |
| `레이스 스택 시작 실패` 로 멈춤 | `Ctrl+C` 후 2단계 명령을 다시 입력 (로그: `base.log`, `init_pose.log`) |
| 차가 출발하지 않음 | `mppi.log` 확인. `Ctrl+C` 후 다시 실행 |

### (참고) 스크립트 없이 손으로 띄우기: 터미널 3개
`run_demo.sh` 가 하는 일을 손으로 하는 방법입니다. 새 터미널은 호스트에서 `docker ps` 로 컨테이너 이름을 보고 `docker exec -it -u misys <컨테이너 이름> bash` 로 엽니다.
**새 터미널을 열 때마다** 먼저 아래 두 줄을 입력합니다 (ROS 명령을 쓰기 위한 준비).
```bash
source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
```
```bash
# 터미널 1: 시뮬레이터 + RViz + 파티클 필터
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf

# 터미널 2: (RViz 가 뜬 뒤) 파티클 필터 처음 위치 = 공식 출발 자세, 그다음 race_manager
python3 ~/final_demo/init_pf_pose.py --source map --x=6.082 --y=-10.535 --yaw=-1.7291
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
2. 설치: `biased_mppi` 패키지, 팀 파티클 필터, 공식 평가 설정(교수님 12/11 배포본), `~/final_demo/`, 이 README, 커밋 기록. 바꾸기 전 파일은 `~/forza_ws/backup_final_demo_<시각>/` 에 보관합니다.
3. `colcon build` (바뀐 패키지만) 후 설치를 확인합니다. 끝에 `==== [install] 완료 ====` 가 나오면 2단계부터 하면 됩니다.

---

## [변경 사항들]

수업 race stack(`~/forza_ws/race_stack`, `misys:forza_full`) 대비 바뀐 것 전부입니다. F1Tenth Gym 시뮬레이터와 race_manager 코드는 고치지 않았습니다.

### 1. 새 패키지 `biased_mppi` (주행 코드: 플래너 겸 컨트롤러 1개)
- 위치: `race_stack/biased_mppi/` (원본: 저장소 `biased_mppi/`). 노드 `biased_mppi_node`, 실행 `biased_mppi_launch.xml`, 설정 `config/biased_mppi.yaml` (실험 B46 설정)
- 입력 `/scan`, `/car_state/odom`(파티클 필터 위치), `/global_waypoints_scaled`(레이스라인) → 출력 `/drive` (조향, 속도)
- 알고리즘: Trevisan & Alonso-Mora, "Biased-MPPI" (IEEE RA-L 2024) 의 공식 구현(tud-amr/mppi_torch, simple 모드)을 C++ 로 옮김.
  매 주기(40 Hz) 조향·속도 입력열 샘플을 차량 모델로 예측하고, 비용(충돌, 벽·장애물 여유, 레이스라인 거리, 속도)으로 가중 평균해 하나의 명령을 냅니다.
- 보조 제어기(prior): 레이스라인을 옆으로 옮긴 선의 Pure Pursuit, Follow-the-Gap, 벽에 붙었을 때의 짧은 후진 동작.
  이것들은 **MPPI 샘플 후보만 만들고 `/drive` 를 내지 않습니다.** 어떤 후보든 MPPI 비용으로 평가해 섞은 결과 하나만 나가므로 MUX 가 아닙니다.
- 장애물은 매 주기 라이다 점으로만 봅니다. 트랙 구간·좌표·웨이포인트 번호별로 따로 정한 값은 없습니다.

### 2. 파티클 필터 (수업 `particle_filter` 패키지의 파일 1개를 고침)
- `race_stack/particle_filter/particle_filter/particle_filter.py` (원본 대비 diff: 저장소 `race_stack_changes/particle_filter.diff`)
- 오도메트리 이동량을 EKF 위치 차이 대신 EKF 속도 × 메시지 간격으로 계산, 시스템 시계 점프와 EKF 멈춤 대응 (지민혁, 11/24)
- 내보내는 위치의 시각(stamp) 옵션 `pose_stamp` (국소이, 12/09). 최종은 기본값 `publish` (원본 동작, 12/12 비교 결과: 저장소 `race_stack_changes/README.md`)
- 고친 함수마다 담당자 주석, 나머지 함수는 원본 그대로

### 3. 공식 평가 설정 (교수님 12/11 배포본을 그대로 넣음, 우리가 고친 것 아님)
- `stack_master/config/SIM/sim.yaml` (출발 자세), `utilities/nodes/race_manager/` 의 `scorer.py`, `obstacle_spawner.py`, `report.py`, `config/race_manager_params.yaml` (session 채점)
- 원본: 저장소 `final_setting/`

### 4. 실행 스크립트 (race stack 밖, `/home/misys/final_demo/`)
- `run_demo.sh`: 위 [레이스 스택 사용법]의 한 줄 실행
- `init_pf_pose.py`: 파티클 필터 처음 위치를 지도 좌표(공식 출발 자세)로 맞춤. GT 를 쓰지 않습니다

### GT 사용 여부
- 주행 중 GT(`/car_state/odom_GT`, GT TF, 장애물 정답 위치) 사용 없음. 위치는 파티클 필터(`pose_source:=pf`)만 씁니다.
- 주행 노드가 쓰는 TF 는 라이다 → 차체(`laser` → `base_link`) 장착 위치뿐입니다.
- `/car_state/odom_GT` 는 race_manager(공식 채점)만 씁니다.

---

## [내부 조사가 요구되는 파일들]

조사 폴더: **`/home/misys/2026-ADP-Project`** (`.git` 포함, 커밋 기록 = `/home/misys/git_commit_history.txt`)
- race stack 안의 설치본(`race_stack/biased_mppi` 등)은 이 저장소에서 복사한 것이라 기록은 저장소에서 봅니다.
- 팀원별 커밋: `cd /home/misys/2026-ADP-Project && git log --stat --author="이름"` (예: `--author="이해담"`).
  저장소의 `.mailmap` 이 GitHub 계정을 팀원 이름으로 바꿔 보여 줍니다 (qazwsx1121 = 지민혁, soi23476 = 국소이, byeongdsu = 서병수, Daldami = 이해담).
- 한 파일 안에서 함수마다 담당자가 다르면 함수 위에 `abc 함수는 홍길동 담당` 주석을 달았습니다.
- 작업 기간: 11/19 ~ 12/14, PR 32개 (12/12 기준), 각자 자기 계정으로 커밋. PR 은 Create a merge commit 으로 합쳐서 작성자의 커밋이 그대로 남아 있습니다.

### 최종 코드 (주행에 쓰는 것)
| 파일·폴더 | 담당 | 내용 |
|---|---|---|
| `biased_mppi/` (`src/biased_mppi_node.cpp`, `config/biased_mppi.yaml`, `launch/`) | 국소이 | Biased-MPPI 주행 노드 전체. 12/10 SVG-MPPI 대체 후 B0 ~ B56 실험, B46 채택 |
| `biased_mppi/src/pose_stamp_clock.hpp` | 이해담 | 시스템 시계 점프 때 위치 나이 계산 (12/06, 국소이가 노드에 넣음) |
| `race_stack_changes/particle_filter/.../particle_filter.py` | 지민혁, 국소이 | 팀 파티클 필터 (함수별 담당 주석) |
| `exp_tools/tools/init_pf_pose.py` | 이해담, 지민혁 | 파티클 필터 처음 위치 (지도 좌표 방식 이해담, 발행·재시도 지민혁) |
| `install_final_demo.sh`, `final_demo/run_demo.sh`, `final_demo/README.md`, `.mailmap` | 지민혁 | 설치, 한 줄 실행 (순서·재시도는 이해담의 `prepare-b46-run.sh` 를 옮김), 제출 문서 |
| `prepare-b46-run.sh` | 이해담 | 공식 설정으로 주행 준비 (WSL 에서 컨테이너에 기본 스택·PF 초기화·race_manager) |
| `final_setting/` | (교수님 배포본) | 이해담이 저장소에 반영. 우리 기여 아님 |

### 실험·측정 도구 (주행 코드 아님, 설치하지 않음)
`exp_tools/` 는 평가 방식(장애물 1/3/5, IMU/odom 노이즈, 10랩·180초)으로 후보를 같은 조건에서 비교하려고 만든 도구와 실험 기록입니다. 주행에는 쓰지 않아 [변경 사항들]에는 넣지 않았습니다.
| 파일·폴더 | 담당 |
|---|---|
| `exp_tools/tools/run_exp.sh`, `run_cases.sh`, `exp_monitor.py`, `odom_imu_noise.py`, `obstacle_noise.py`, `scan_noise.py`, `tune.py`, `tune_eval.py`, `param_scheduler.py` 등 | 지민혁 (`run_exp.sh` 의 지도 좌표 초기화 부분 이해담, Biased 모드·가이드 기록 부분 국소이) |
| `exp_tools/tools/learn_grid.py`, `learn_log.py`, `speed_sweep.py`, `exp_tools/analysis/robust_summary.py`, `near_miss.py` | 국소이 |
| `exp_tools/results/1210_biased/`, `1211_biased/`, `exp_tools/configs/exp1211/`, `B46 실험결과.md` | 국소이 (Biased-MPPI 실험 기록) |
| `exp_tools/pylib/` | 외부 라이브러리 사본 (numpy, optuna, tqdm). 우리 코드 아님 |

### 중간 결과물 (최종 코드 아님, 팀 합의로 기록 보관)
| 폴더 | 담당 | 내용 |
|---|---|---|
| `archive/svg_mppi/` | 지민혁, 국소이 | 11/19 ~ 12/10 SVG-MPPI (공식 번들 + 튜닝, 헤어핀 가이드, 학습). 12/10 회의에서 중단 |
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

`run_demo.sh` 로 공식 설정(출발 자세, session 채점)에서 잰 결과입니다. 최고 랩 시간은 랩 수가 가장 많은 session 의 값입니다.

| 장애물 | seed | highest_lap_count | best_lap_time [s] | 기록 파일 |
|---|---|---|---|---|
| 1 | (측정 후 기입) | | | |
| 3 | (측정 후 기입) | | | |
| 5 | (측정 후 기입) | | | |

- 영상: `final_demo.mp4` (장애물 1, 3, 5 개 순서로 이어 붙임)
- 참고 (개발 중 측정, 평가 방식 도구 `exp_tools`, IMU/odom 노이즈 켬, 첫 충돌에서 종료): B46 장애물 5개 10랩 18 seed 중 18 무충돌 (`exp_tools/results/1211_biased/README.md`)
