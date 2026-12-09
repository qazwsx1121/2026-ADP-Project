# 2026-ADP-Project

숭실대 2026-2학기 「자율주행 프로그래밍」 8조 팀 프로젝트 저장소입니다.
ForzaETH race stack(ROS 2 Humble)의 PP/TLN 컨트롤러를 **SVG-MPPI**(Honda et al., ICRA 2024)로 교체하고, 상황별 파라미터 학습을 붙여 기말 평가 맵 **berlin**에서 주행합니다.

```
                                        svg_mppi_node
/scan  /car_state/odom          ┌──────────────────────────────────────────┐
/global_waypoints_scaled   →    │ SVG-MPPI → 첫 조향 입력                   │  →  /drive
                                │ (pp.enable: true 이면 궤적 위 PP 조향)   │      (속도 = 레이스라인 속도)
                                └──────────────────────────────────────────┘
                                      ↑
               param_scheduler (학습된 파라미터를 주행 중 적용, 트랙 구간·좌표별 값 없음)
```

- **[12/07 변경] `/drive` 조향은 SVG-MPPI의 첫 조향 입력을 그대로 씁니다** (`pp.enable: false`, 설정 파일 2개의 기본값). 12/02~12/06에는 SVG-MPPI가 궤적만 만들고 Pure Pursuit(PP)가 그 궤적을 따라가며 조향했습니다.
- 주행 중에 컨트롤러를 바꿔 끼우는 경로(MUX)는 없습니다. `pp.enable`은 시작할 때만 정하는 설정입니다(주행 중 변경 불가). PP 방식으로 돌리려면 설정 파일에서 `pp.enable: true`로 바꿉니다.
- 다시 MPPI 조향으로 바꾼 이유(12/07, 평가 방식 + pf 위치 추정): 충돌 직전 기록을 보면 PP 방식은 장애물을 1~2초 전에 감지하고도 거의 꺾지 않고(최대 조향 0.06~0.19 rad, 4 m/s 이상) 부딪히는 경우가 대부분이었습니다. 미리 보고도 부딪히는 주행 6개 × 2회(멈추기 전까지)에서 3바퀴 완주는 PP 4/8, MPPI 조향 6/8이었습니다. PP가 매번 부딪힌 장애물(장애물 1개 seed 42)은 MPPI 조향이 두 번 모두 피했습니다. 비용은 랩타임 약 0.2~0.3초입니다. 아래 "주요 결과 요약" 참고.
- MPPI 첫 조향 입력은 샘플링 잡음 때문에 매 주기 흔들립니다(100스텝당 방향 전환 약 11~12회, PP는 약 1.4회). 이 떨림은 남아 있습니다.
- 학습 결과는 `/drive`를 직접 내지 않고, MPPI의 파라미터만 바꿉니다.
- 공식 SVG-MPPI 알고리즘 코드는 그대로 컴파일하고, 수정은 옵션 1건뿐입니다(조향 변화율 비용 `common.q_steer_rate`, 기본값 0 = 공식 동작). 우리가 만든 것은 ROS 2 연결 노드와 실험·학습 도구입니다.

## 저장소 구조

| 경로 | 내용 |
|---|---|
| [`svg_mppi/`](svg_mppi/) | ROS 2 연결 노드 패키지 (공식 ROS 1 노드 3개를 노드 1개로 이식, 주행 중 파라미터 변경, 연속 장애물용 가이드 기준 경로 등). 자세한 내용은 [`svg_mppi/README.md`](svg_mppi/README.md) |
| [`proj-svg_mppi/`](proj-svg_mppi/) | 공식 SVG-MPPI 코드 ([kohonda/proj-svg_mppi](https://github.com/kohonda/proj-svg_mppi), MIT). 수정 1건: `common.q_steer_rate` 옵션 추가, 기본 0 = 공식 동작 |
| [`svg_mppi_exp/tools/`](svg_mppi_exp/tools/) | 실험 실행(`run_exp.sh`, `batch*.sh`), 학습(`train.sh`, `tune.py`), 검증(`validate.sh`), 주행 중 파라미터 적용(`param_scheduler.py`), 노이즈 실험(`obstacle_noise.py`, `scan_noise.py`, `noise_sweep.sh`) |
| [`svg_mppi_exp/configs/`](svg_mppi_exp/configs/) | 실험별 파라미터 파일, 학습 탐색 범위(`tune_space.yaml`) |
| [`svg_mppi_exp/analysis/`](svg_mppi_exp/analysis/) | 결과 요약·그래프 스크립트 |
| [`svg_mppi_exp/report/`](svg_mppi_exp/report/) | 실험 보고서 (`index.html`, 그림) |
| `svg_mppi_exp/pylib/` | Optuna 등 파이썬 라이브러리 (컨테이너에 pip 없이 쓰기 위해 포함) |
| [`apply_to_pc.sh`](apply_to_pc.sh) | 저장소 내용을 이 PC(컨테이너)에 적용: 코드 갱신 + 빌드, 실험·학습 결과는 보존 |
| [`학교PC_시작하기.md`](학교PC_시작하기.md) | 학교 PC에서 세팅 → 학습 → 검증까지 단계별 안내 |
| [`학교PC_노이즈실험.md`](학교PC_노이즈실험.md) | 평가 때 장애물 노이즈 대비: 노이즈 실험, 노이즈를 켠 학습·검증 |
| [`학교PC_pf검증.md`](학교PC_pf검증.md) | 학교 PC(우분투)에서 pf 위치 추정 안정화 검증 절차·판단 기준 (Claude Code 인수인계 포함) |

## 시작하기

수업용 Docker 컨테이너(이미지 `misys:forza_full`) 안에서 실행합니다. 호스트가 우분투든 WSL이든, 실행은 컨테이너 안에서 하므로 같습니다. 도구들은 컨테이너의 `~/shared_dir`(호스트와 공유되는 폴더)과 `~/forza_ws/race_stack`을 씁니다.

```bash
# [컨테이너] 처음 한 번
cd ~/shared_dir && git clone https://github.com/qazwsx1121/2026-ADP-Project.git
bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh

# [컨테이너] 저장소가 바뀌었을 때
cd ~/shared_dir/2026-ADP-Project && git pull
bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh
```

`apply_to_pc.sh`가 하는 일:
1. `~/shared_dir/svg_mppi_exp`의 코드 폴더(`tools`, `configs`, `analysis`, `report`, `pylib`)와 안내서를 저장소 것으로 갱신합니다. **`runs/`, `tuning/` 같은 실험·학습 결과는 건드리지 않습니다.**
2. `~/shared_dir/proj-svg_mppi`(공식 코드)를 갱신합니다.
3. `~/forza_ws/race_stack/svg_mppi`를 저장소 것으로 바꾸고(기존 것은 `svg_mppi_exp/backup/`에 보관) 빌드합니다.

- 학습이나 실험이 돌고 있으면 아무것도 바꾸지 않고 멈춥니다(실행 중인 스크립트를 덮어쓰면 그 실행이 깨지기 때문).
- `git clone`은 호스트에서 해도 됩니다. 호스트의 공유 폴더(우분투 `dkrun.sh` 기준 `~/shared_dir`)에 받으면 컨테이너에서도 보입니다.
- 새 터미널마다 `source /opt/ros/humble/setup.bash`, `source ~/forza_ws/race_stack/install/setup.bash`가 필요합니다. `~/.bashrc`에 추가해 두면 편합니다.

### 1209_v3 (C24) 실행 방법

`1209_v3` 의 기본 설정(`svg_mppi_light.yaml`)은 실험 C24 입니다. 아래 순서대로 하면 C24 로 주행합니다.

```bash
# [컨테이너] 1) 브랜치 받기 (실험·학습이 돌고 있지 않을 때)
cd ~/shared_dir/2026-ADP-Project && git fetch origin && git checkout 1209_v3 && git pull

# 2) 적용 + 빌드: svg_mppi, 공식 코드 사본(proj-svg_mppi, C24 수정 포함), particle_filter(팀 PF) 를 바꾸고 빌드
bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh

# 3) 터미널 3개를 새로 열고 각각
source /opt/ros/humble/setup.bash && source ~/forza_ws/race_stack/install/setup.bash

# 4) 주행 (T1 -> T2 -> T3 순서, 앞 터미널이 뜬 뒤)
PF_STAMP_SCAN=2 ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf   # T1 시뮬 + PF (실험과 같은 PF 시각 설정)
ros2 launch svg_mppi svg_mppi_launch.xml                                                         # T2 SVG-MPPI, 기본 설정 = C24
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=3     # T3 장애물 1, 3, 5 중 선택
```

- **빌드를 꼭 다시 해야 합니다** (2번). C24 의 예측 길이 조절, 안전 감속, guide 개선은 노드 코드에 있어서, 예전 빌드로 돌리면 새 파라미터가 무시되어 C24 가 아닙니다.
- `PF_STAMP_SCAN=2` 는 PF 자세 시각을 갱신 시작 시각으로 찍습니다(C6b, C24 실험 조건). 빼도 주행은 되지만(PF 기본값 `publish`, 비교 seed 장애물 3개 5/5) 10바퀴가 약 2.6 s 느렸습니다.
  PF 노드가 시작할 때 한 번 읽으므로 주행 중 `ros2 param set` 으로는 바뀌지 않습니다.
- C24 로 돌고 있는지 확인: T1 로그 `[C6b] pose stamp: update_start`, T2 시작 로그 `safety speed governor: on (decel 3.0, margin 0.30, v_min 0.80, accel_up 2.0)`,
  주행 중 5초마다 `horizon: 16 x 0.0xx s at x.xx m/s` (속도가 3.3 m/s 이하면 0.075 s, 5 m/s 이상이면 0.050 s).
- 실험 도구로 10바퀴 평가 1회 (자동 복구 없음, 첫 충돌 / 10바퀴 / 180초 중 먼저 오는 것에서 종료, 결과는 `~/shared_dir/svg_mppi_exp/runs/`):

```bash
PF_STAMP_SCAN=2 bash ~/shared_dir/svg_mppi_exp/tools/run_exp.sh c24_o3_s2026 obs=3 seed=2026 eval=1 maxlaps=10 dur=180
```

- 다른 실험 설정과 비교하려면 `params=<yaml>` 를 붙입니다(예: `params=~/shared_dir/svg_mppi_exp/configs/learn1/s4_best_t38.yaml` = 학습1).
  C24 와 같은 파일은 `svg_mppi_exp/configs/exp1208/C24_horizon_v.yaml` 입니다.

### 주행 (터미널 3개)

```bash
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf        # T1 시뮬 (RViz 포함, 위치추정은 파티클 필터)
ros2 launch svg_mppi svg_mppi_launch.xml                                                 # T2 SVG-MPPI (MPPI 조향)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=0   # T3
```

- T2 기본 설정은 `svg_mppi_light.yaml`입니다(샘플 3000, 스레드 4). 실험·검증은 모두 이 설정으로 했습니다. 공식 샘플 수(8000)로 돌리려면 T2에
  `params:=$(ros2 pkg prefix svg_mppi)/share/svg_mppi/config/svg_mppi.yaml`을 붙입니다(이 PC에서는 계산이 25 ms를 넘음).
- [12/07 학습1] `svg_mppi_light.yaml` 에 4단계 Optuna 최고 설정(`svg_mppi_exp/configs/learn1/s4_best_t38.yaml`)의 값 8개를 넣었습니다: 속도 배율 1.244, guide 켬, guide 시작 거리 4.54 m, 회피 중 속도 배율 0.83, guide 곡률 기준 1.08, 충돌 비용 1.31, 조향 공분산 0.0144, 예측 16스텝.
- [12/09 1209_v3] `svg_mppi_light.yaml` 을 실험 C24 설정(`svg_mppi_exp/configs/exp1208/C24_horizon_v.yaml`, 파라미터 139개 모두 같음)으로 바꿨습니다.
  학습1 대비 바뀐 내용과 모든 실험 결과는 `svg_mppi_exp/results/1208_robust/SUMMARY.md`·`README.md` 에 있습니다. C24 10바퀴 완주 결과(이 PC, PF 자세 시각 = 갱신 시작):
  비교 seed 5개(2026, 7, 11, 42, 5) 장애물 3개 5/5·5개 5/5, 새 seed 301~325 장애물 3개 24/25, 새 seed 311~320 장애물 5개 9/10,
  10바퀴 약 140.6 s(장애물 3개)·145.5 s(5개), 계산 p95 12.8 ms / p99 13.0 ms. 남은 충돌은 대부분 벽에 가려 늦게 보이는 헤어핀 출구(s 24 부근) 장애물.
  위치 추정은 PF 자세 시각을 갱신 시작 시각으로 찍는 설정으로 실험했습니다(팀 PF `pose_stamp:=update_start` 또는 환경 변수 `PF_STAMP_SCAN=2`).
  PF 기본값(publish)으로도 비교 seed 장애물 3개 5/5 완주했고 10바퀴가 약 2.6 s 느렸습니다.
- 주행 중 파라미터 변경: `ros2 param set /svg_mppi <이름> <값>` (예: `reference_sdf.reference_speed_scale 1.2`, `svg_mppi.lambda 1.0`, `guide.enable true`)

### Berlin 데모의 지도 기준 PF 초기화

컨테이너 공유 폴더에 이 버전을 준비하고 기존 설치 절차(`apply_to_pc.sh`)를 적용한 뒤 실행합니다. `init_x`, `init_y`는 Berlin `map` 프레임의 미터 좌표이고, `init_yaw`는 +x 방향 기준 반시계방향 라디안입니다. 아래 값은 시작 자세 예시입니다. 데모에서 정한 출발 좌표와 방향으로 세 값을 모두 지정하세요.

```bash
bash ~/shared_dir/svg_mppi_exp/tools/run_exp.sh berlin_demo \
  pose=pf init_source=map init_x=0.50 init_y=1.25 init_yaw=-0.70 \
  obs=0 eval=1 dur=180
```

지도 초기화 노드는 `/initialpose`에 지정한 자세를 보내고 `/pf/viz/inferred_pose`로 수렴 여부를 확인합니다. 위치 오차가 1 m 미만이고 방향 오차가 30° 미만이면 SVG-MPPI를 시작합니다. 초기화를 확인하지 못하면 실행을 종료합니다. 로그는 실행 결과 폴더의 `init_pose.log`에 있습니다.

데모 모드에서 **초기화 노드의 구독 토픽은 `/pf/viz/inferred_pose`뿐**입니다. 자동 복구는 꺼집니다. 기존 실험 로그와 채점의 GT 사용, 제공 스택의 EKF 입력은 기존 설정을 따릅니다. 기존처럼 `pose=pf`로 실행하거나 `init_source=gt`를 지정하면 실험용 GT 초기화를 사용합니다.

### 실험·학습

```bash
C=~/shared_dir/svg_mppi_exp/configs
bash ~/shared_dir/svg_mppi_exp/tools/run_exp.sh check dur=60 obs=0 params=$C/school_light_t8.yaml     # 1회 실험
bash ~/shared_dir/svg_mppi_exp/tools/train.sh berlin_v1 trials=60 laps=4 seed=100 params=$C/<설정>.yaml  # 학습
```

설정 고르는 법, 학습·검증 절차, 문제 해결은 [`학교PC_시작하기.md`](학교PC_시작하기.md)에 정리되어 있습니다.

실험 도구는 차량 위치를 **`pose_source:=pf`(파티클 필터)로 기본 실행**합니다(교수님 답변 11/20: gt는 정성 평가 감점, `/map` 사용은 GT 아님). 예전 결과와 비교할 때만 `pose=gt`를 줍니다. 기록 노드가 pf 위치 오차(GT 대비)를 `trace.csv`에 남기고, `summarize.py`/`group_summary.py`가 `loc_*` 열로 보여 줍니다. 11/20 이전 결과는 모두 gt 기준입니다.

노이즈를 켠 실험은 `run_exp.sh`에 옵션을 더하거나(`onoise=0.10 orot=1` 장애물 위치·회전, `snoise=0.03 sdrop=0.02 sghost=0.005` 라이다, `vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002` IMU/odom — EKF 입력에 섞음) `noise_sweep.sh`로 한 번에 돌립니다. 자세한 내용은 [`학교PC_노이즈실험.md`](학교PC_노이즈실험.md)에 있습니다.

```bash
bash ~/shared_dir/svg_mppi_exp/tools/noise_sweep.sh base=$C/<설정>.yaml        # 노이즈 강건성 실험 (약 2시간 15분)
bash ~/shared_dir/svg_mppi_exp/tools/train.sh berlin_noise params=$C/<설정>.yaml noise="onoise=0.10 orot=1 snoise=0.03 sdrop=0.02 sghost=0.005"
```

## 주요 결과 요약

- **λ 3.0 → 1.0**: berlin 왼쪽 위 S자 헤어핀에서 막다른 공간 진입이 장애물 0 기준 39랩 중 13회 → 44랩 중 0회.
- **충돌 지도 부풀림 rigid → circle 0.15 m**: 장애물 4개, seed 5개 각 240 s 기준 28랩·충돌 34회 → 65랩·충돌 11회.
- 아래 두 결과는 11/22 공지 이전 방식(gt 위치, 장애물 4개, 자동 복구, 헤어핀 구간 표)으로 잰 것입니다. 공지에 맞춰 구간 표를 없애고 곡률 규칙(`guide.max_curvature`)으로 바꿨으며, pf + 평가 방식(장애물 1/3/5, 첫 충돌까지 연속 랩)으로 다시 재는 중입니다.
- **장애물 노이즈 대비** (seed 3개, 각 240 s, guide + 헤어핀 구간 표): 장애물 위치 σ 0.10 m + 회전 무작위에서는 43랩 무충돌. 라이다 노이즈(거리 σ 3 cm, 빔 누락 2%, 허상 점 0.5%)에서는 충돌 5 → 11회로 늘어, 라이다 외톨이 점 제거 필터(`local_costmap.filter_isolated`, 기본 꺼짐)를 추가하고 학교 PC에서 확인 중.
- **조향 = MPPI 궤적 위 Pure Pursuit** (12/03, pf, 장애물 3개, seed 14개): 연속 랩은 MPPI 조향과 차이 없음(73 대 81, seed마다 나음 5 / 못함 6 / 같음 3). 최고 랩 0.16~0.26초 단축, 조향 방향 전환 100스텝당 11.6 → 1.4회.
- **조향 = MPPI 직접 (12/07, 현재 기본값)**: 평가 방식(첫 충돌에서 종료)으로 pf 수정을 적용해 기준선(PP, 장애물 1/3/5 × seed 5)을 재니, 평균 연속 랩 3.2 / 2.0 / 1.0이었고 충돌 14건이 모두 장애물 충돌이었습니다. 그중 11건은 1~2초 전에 감지하고도 거의 꺾지 않고 부딪혔습니다. 그런 주행 6개로 비교했습니다(3바퀴 또는 충돌에서 종료, 반복 2회 예정이었으나 중간에 멈춤, 구성당 7~8회). 3바퀴 완주는 PP 4/8, **MPPI 조향 6/8**, PP lookahead 단축(offset·time 0.15, min 0.4) 0/8(출발 6~11초에 벽·장애물 충돌), 속도 0.85배 5/7(랩 18.3초라 10바퀴가 3분 초과)이었습니다. 랩타임은 PP 15.4~15.6초, MPPI 조향 15.6~15.8초입니다. 주행마다 결과가 크게 흔들려(같은 조건에서 10바퀴 ↔ 0바퀴) 이 차이는 아직 추세 수준입니다.
- 상세 근거는 [`svg_mppi/README.md`](svg_mppi/README.md)와 [`svg_mppi_exp/report/`](svg_mppi_exp/report/)를 참고하세요.

## 일정

- 최종 평가: **2026-12-16 13:00–18:00, 문화관 408호**, 팀당 최대 30분 (직접 세팅 후 실시간 파라미터 조정 시연)
- 맵: berlin / seed 비공개 (랜덤으로 간주하고 여러 seed로 검증)

## 팀

8조 — 지민혁, 이해담, 국소이, 서병수

## 참고

- Honda et al., "Stein Variational Guided Model Predictive Path Integral Control: Proposal and Experiments with Fast Maneuvering Vehicles", ICRA 2024 ([arXiv:2309.11040](https://arxiv.org/abs/2309.11040))
- 공식 코드: https://github.com/kohonda/proj-svg_mppi
- ForzaETH race stack: https://github.com/ForzaETH/race_stack

---

# 최종 제출 안내 (`/home/misys/README.md`용)

## [레이스 스택 사용법]

터미널 3개를 **모두 컨테이너(`misys:final_demo`) 안에서** 엽니다. 각 터미널에서 먼저 아래 3줄을 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
cd ~/forza_ws/race_stack
```

실행 순서는 T1 → T2 → T3이고, 각 명령은 앞 터미널이 뜬 뒤 실행합니다.

```bash
# [터미널 1] 시뮬레이터 + 위치추정(파티클 필터) + RViz  (RViz는 이 launch가 함께 띄움)
#   PF_STAMP_SCAN=2: PF 자세 시각 = 갱신 시작 시각 (C24 실험 조건, 1209_v3 부터)
PF_STAMP_SCAN=2 ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf

# [터미널 2] Race Stack (SVG-MPPI, MPPI 조향, 기본 설정 svg_mppi_light.yaml = 실험 C24)
ros2 launch svg_mppi svg_mppi_launch.xml

# [터미널 3] Race Manager (num_obstacles는 1, 3, 5 중 선택)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=1
```

- 위치추정은 반드시 `pose_source:=pf`입니다(gt는 감점).
- T2는 기본으로 `svg_mppi_light.yaml`(= 실험 C24)을 씁니다(샘플 3000, 스레드 4, 계산 p95 12.8 ms / p99 13.0 ms, 이 PC). 다른 설정 파일을 쓰려면 `params:=<yaml 경로>`를 붙입니다.
- 평가 중에는 파라미터를 바꾸지 않습니다. 시뮬레이터와 Race Manager는 수정하지 않았습니다.
- 환경변수는 터미널 3개에서 `ROS_DOMAIN_ID`가 같아야 합니다(기본값 그대로 쓰면 됩니다).

## [변경 사항들]

기본 이미지(`misys:forza_full`) 대비 변경 내용입니다(근거: 이 저장소 Git 기록, `race_stack_changes/particle_filter.diff`).

| 구분 | 위치 | 내용 / 목적 |
|---|---|---|
| 추가 ROS 패키지 | `~/forza_ws/race_stack/svg_mppi` (원본: `svg_mppi/`) | SVG-MPPI 노드 (조향 = MPPI 첫 조향 입력, `pp.enable: true`면 궤적 위 Pure Pursuit). `/scan`, `/car_state/odom`, `/global_waypoints_scaled` → `/drive`. 주행 중 컨트롤러 전환(MUX) 없음 |
| 추가 외부 코드 | `proj-svg_mppi/` | 공식 SVG-MPPI(kohonda/proj-svg_mppi, MIT, f4fb7b7)를 컴파일 |
| 수정 파일 (공식 코드) | `proj-svg_mppi/src/mppi_controller/include/mppi_controller/common.hpp`, `mpc_base.hpp`, `src/mpc_base.cpp` | 조향 변화율 비용 `common.q_steer_rate` 추가: 예측 조향각 변화율의 제곱에 가중치를 곱해 비용에 더함. 조향 떨림을 줄이려는 실험용 옵션이며, 기본값 0이면 공식 동작과 같음. 본 검증에서 0.01은 랩타임 손실로 채택하지 않아 설정값은 0. 수정 위치는 `[team 8` 주석으로 표시 |
| 수정 파일 | `particle_filter/particle_filter/particle_filter.py` | 오도메트리 이동량을 속도 x 간격으로 계산, 시스템 시계 점프 대응 (pf 위치 순간이동 방지) |
| 추가 도구 | `svg_mppi_exp/tools/`, `configs/`, `analysis/` | 실험·학습·검증, 주행 중 파라미터 적용(`param_scheduler.py`) |
| 추가 파이썬 라이브러리 | `svg_mppi_exp/pylib/` | Optuna 등 (pip 없이 사용하기 위해 포함) |
| 설정 | `svg_mppi/config/svg_mppi.yaml`, `svg_mppi_light.yaml`, `launch/svg_mppi_launch.xml` | SVG-MPPI·PP 파라미터. 실행 파일 기본 설정은 `svg_mppi_light.yaml` |

- 설치: `bash apply_to_pc.sh` (코드 갱신 + 빌드). 최종 제출 시에는 `install_final_demo.sh`로 위 변경을 `misys:forza_full`에 설치해야 합니다. **`install_final_demo.sh`는 아직 작성되지 않았습니다.**
- 새로 설치한 apt/pip 패키지와 버전: **미확인(확인 후 기록 필요)**.

## [내부 조사가 요구되는 파일들]

| 파일 | 담당자 | 구현 내용 |
|---|---|---|
| `svg_mppi/src/svg_mppi_node.cpp` | 미확인(`git log --stat --author`로 확인 필요) | ROS 2 연결 노드 |
| `race_stack_changes/particle_filter/particle_filter/particle_filter.py` | 미확인 | 오도메트리 이동량 계산 수정 |
| `svg_mppi_exp/tools/` | 미확인 | 실험·학습 도구 |

- Git 작성자는 현재 `qazwsx1121`, `지민혁` 두 이름만 확인됩니다. 팀원(지민혁, 이해담, 국소이, 서병수)별 담당은 실제 기록 확인 후 채웁니다. 임의로 지정하지 않았습니다.
- 최종 코드에서 제외된 실험 코드 여부: **미확인**.

## [자체 평가 결과]

아래 값은 아직 공식 평가 방식으로 확정 측정하지 않았습니다.

| 항목 | 값 |
|---|---|
| obs1_best_lap_time | 미측정 |
| obs1_highest_lap_count | 미측정 |
| obs3_best_lap_time | 미측정 |
| obs3_highest_lap_count | 미측정 |
| obs5_best_lap_time | 미측정 |
| obs5_highest_lap_count | 미측정 |

Best lap time은 해당 장애물 조건에서 highest lap count를 달성한 같은 주행에서 얻은 값만 씁니다.
