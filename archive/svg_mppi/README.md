> **[12/10 보관]** 8조는 12/10 회의에서 SVG-MPPI 사용을 중단했습니다. 이 폴더(`archive/svg_mppi/`)는 11/19~12/10에 SVG-MPPI로 한 시도와 결과를 기록으로 남긴 것입니다.
> - 아래 본문은 보관 직전 저장소 루트의 README입니다. 그 뒤로 내용을 고치지 않았습니다.
> - 보관 직전 main의 마지막 커밋은 `b1170e9`입니다. 그 시점의 전체 파일은 `git checkout b1170e9`로 볼 수 있습니다.
> - 본문의 링크 중 `svg_mppi/`, `proj-svg_mppi/`, `docs/`는 이 폴더 안에 있습니다. `svg_mppi_exp/`(실험 도구·결과)는 저장소 루트에 있습니다. 12/10 정리 때 이름을 `exp_tools/`로 바꿨으므로 `../../exp_tools/`로 찾으면 됩니다 (본문의 `~/shared_dir/svg_mppi_exp` 명령도 같음).
> - 여기 있는 `install_final_demo.sh`는 SVG-MPPI를 설치하는 예전 버전입니다.
> - **담당 (12/14 git blame 으로 확인)**: 맨 아래 "최종 제출 안내" 절은 SVG-MPPI 시절 초안이라 제출에 쓰지 않았습니다. 그 절의 담당 표만 12/14 에 확인한 값으로 고쳤습니다. 제출 문서는 저장소 맨 위의 `README.md` 입니다.
>   - `svg_mppi/` (ROS 2 연결 노드 `svg_mppi_node.cpp` 2073줄, 설정 yaml, launch, CMake): **지민혁** (지금 내용 전부). 11/19 ~ 12/10 팀의 주행 코드
>   - `proj-svg_mppi/`: 공식 코드. 추가한 함수 `steer_rate_cost`(`common.q_steer_rate`)만 지민혁
>   - 국소이: 노드 수정 (12/07 시계 점프 수정 반영, 12/08 ~ 12/09 실험 C1 ~ C28, 커밋 기록), 학습 결과. 보관본 코드에는 들어 있지 않음

# 2026-ADP-Project

숭실대 2026-2학기 「자율주행 프로그래밍」 8조 팀 프로젝트 저장소입니다.
ForzaETH race stack(ROS 2 Humble)의 PP/TLN 컨트롤러를 **SVG-MPPI**(Honda et al., ICRA 2024)로 교체하고, 상황별 파라미터 학습을 붙여 기말 평가 맵 **berlin**에서 주행합니다.

```
                                        svg_mppi_node
/scan  /car_state/odom          ┌──────────────────────────────────────────┐
/global_waypoints_scaled   →    │ [플래너] SVG-MPPI → 최적 예측 궤적 0.75 s │
                                │        ↓                                 │  →  /drive
                                │ [컨트롤러] Pure Pursuit → 조향            │      (속도 = 레이스라인 속도)
                                └──────────────────────────────────────────┘
                                      ↑
               param_scheduler (학습된 파라미터를 주행 중 적용, 트랙 구간·좌표별 값 없음)
```

- **플래너 1개 + 컨트롤러 1개** 구조입니다. SVG-MPPI는 장애물을 피하는 최적 예측 궤적(경로)만 만들고, `/drive`의 조향은 항상 Pure Pursuit(PP)가 그 궤적을 따라가며 냅니다. MPPI 자신의 조향 입력은 내보내지 않습니다.
- 주행 중에 컨트롤러를 바꿔 끼우는 경로(MUX)는 없습니다. `pp.enable`은 시작할 때만 정하는 설정이며(주행 중 변경 불가), 기본값은 true입니다.
- PP를 붙인 이유: MPPI 첫 조향 입력은 샘플링 잡음 때문에 매 주기 흔들립니다(100스텝당 방향 전환 약 11~12회). SVG-MPPI 내부 설정(공분산, 지연, λ, 조향 변화율 비용, 출력 평활화)으로는 연속 랩이나 랩타임 손해 없이 줄이지 못했습니다. PP로 궤적을 따라가면 방향 전환이 약 1.4회로 줄고 최고 랩이 0.16~0.26초 빨라졌습니다(장애물 3개, seed 14개, pf).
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
| [`members/`](members/) | 팀원별 조사 작업(다른 플래너·컨트롤러 등). 주행에는 쓰지 않으며 빌드되지 않음. 정리 규칙과 결과 표는 [`members/README.md`](members/README.md) |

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

### 주행 (터미널 3개)

```bash
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf        # T1 시뮬 (RViz 포함, 위치추정은 파티클 필터)
ros2 launch svg_mppi svg_mppi_launch.xml                                                 # T2 SVG-MPPI + PP
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=0   # T3
```

- T2 기본 설정은 `svg_mppi_light.yaml`입니다(샘플 3000, 스레드 4). 실험·검증은 모두 이 설정으로 했습니다. 공식 샘플 수(8000)로 돌리려면 T2에
  `params:=$(ros2 pkg prefix svg_mppi)/share/svg_mppi/config/svg_mppi.yaml`을 붙입니다(이 PC에서는 계산이 25 ms를 넘음).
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
- 아래 두 결과는 11/22 공지 이전 방식(gt 위치, 장애물 4개, 자동 복구, 헤어핀 구간 표)으로 잰 것입니다. 공지에 맞춰 구간 표를 없애고 곡률 규칙(`guide.max_curvature`, 12/09 제거)으로 바꿨으며, pf + 평가 방식(장애물 1/3/5, 첫 충돌까지 연속 랩)으로 다시 재는 중입니다.
- **장애물 노이즈 대비** (seed 3개, 각 240 s, guide + 헤어핀 구간 표): 장애물 위치 σ 0.10 m + 회전 무작위에서는 43랩 무충돌. 라이다 노이즈(거리 σ 3 cm, 빔 누락 2%, 허상 점 0.5%)에서는 충돌 5 → 11회로 늘어, 라이다 외톨이 점 제거 필터(`local_costmap.filter_isolated`, 기본 꺼짐)를 추가하고 학교 PC에서 확인 중.
- **가이드 기준 경로 켬 (곡률 기준 0.65, 곡률 기준은 12/09 제거), 12/06 기본값**: PP 구조, pf, 평가 방식(첫 충돌까지 연속 랩)으로 켬/끔을 같은 seed로 번갈아 비교. 장애물 3개(seed 14) 100 대 30랩, 5개(seed 7) 39 대 8랩, 1개(seed 7) 54 대 28랩. 남은 충돌은 대부분 헤어핀 입구·꼭짓점(s≈22.7~24.9).
- **좁은 틈 감속 (`guide.squeeze_*`), 12/06 기본값**: 가이드 경로가 장애물 옆을 좁게(여유 < 0.35 m) 지날 때 그 여유에 비례해 속도를 제한(1.5 m/s x 여유/0.35, 최소 0.8 m/s). 같은 방식 A/B, 장애물 3개 14쌍 + 5개 7쌍: 연속 랩 125 → 148, 헤어핀 충돌 14 → 5회, 최고 랩 거의 같음.
- **기준 속도 배율 (`reference_sdf.reference_speed_scale`) 1.0 → 1.2, 12/07 기본값**: global_limit 0.5 는 평가 규칙이 아님(사용자 확인). 21경우(장애물 1/3/5 x seed 7, 노이즈 켬) 비교: 1.0 최고 랩 약 15.5초 / 연속 랩 158 / 10랩 완주 11, 1.2 약 12.9초 / 156 / 13, 1.3 약 12.0초 / 142 / 10.
- **스캔-지도 정합으로 가짜 장애물 거르기 (`guide.align_*`), 12/08 기본값**: 급제동 때 위치 추정이 0.4~0.6 m / 0.1~0.23 rad 틀어지면 벽에서 온 라이다 점이 장애물로 잡혀 가이드가 엉뚱한 쪽으로 피함(시카네 seed 256 매번 충돌). 스캔을 ±0.25 rad / ±0.3 m 안에서 돌리고 밀어 지도 벽에 가장 잘 맞는 보정을 찾고, 보정 후 벽에 붙는 점은 장애물에서 뺌(장애물 위치는 그대로). 21경우 3회씩 비교: 연속 랩 평균 140.7 → 157.3, 10랩 완주 12/9/11 → 12/12/12, 계산 p95 9.3 → 10.7 ms. `guide.align_yaw 0` = 끔.
- **헤어핀 대책 (`guide.start_from_plan` 0.5 m, `guide.curv_alat` 4.0), 12/08 기본값**: 차가 계획보다 0.3~0.5 m 뒤처지면 가이드가 차 위치에서 다시 계획해 꼭짓점 직전에 좌/우가 2~3번 뒤집힘 → 차가 계획에서 0.5 m 안이면 직전 계획 위치에서 계획 시작. 장애물 사이 S 자를 2.0 m/s 로 들어가 조향 포화 → 옮긴 경로 곡률로 속도 제한 sqrt(curv_alat/kappa). 21경우 3회씩 비교(정합 켠 상태 기준): 연속 랩 평균 157.3 → 171, 10랩 완주 12/12/12 → 15/13/14, 장애물 5개 최고 랩 약 +0.5 s. 각각 0 = 끔.
- **급커브 안쪽 통과 금지 (`guide.inside_kappa` 0.65, `inside_window` 1.5 m, `w_inside` 50, 12/09 제거) + 출발 대기 (`guide.map_wait` 3 s), 12/09 기본값**: 헤어핀 꼭짓점 뒤 장애물을 커브 안쪽으로 피하면 36/38 충돌(안쪽 선이 차 최소 회전반경보다 좁음), 바깥은 17/19 통과 → 레이스라인 곡률이 큰 곳 근처 장애물은 새로 정할 때 바깥쪽을 고르도록 비용 추가. 또 실행의 약 1/3 에서 정적 지도가 늦게 와 가이드 없이 출발해 출발선 뒤 장애물에 충돌 → 가이드가 지도를 받을 때까지 출발을 최대 3 s 미룸(평가 시간은 차가 움직인 뒤부터라 손해 없음). 21경우 3회씩 비교: 연속 랩 평균 171 → 183.7, 10랩 완주 15/13/14 → 14/15/17. `inside_kappa 0` / `map_wait 0` = 끔.
- **레이스라인 곡률 문턱 규칙 제거 (`guide.max_curvature`, `guide.inside_kappa`), 12/09**: 교수님 피드백 - 곡률 값에 의존하는 문턱은 주어진 트랙의 랩타임을 줄이기 위한 하드코딩으로 평가될 수 있고, 다른 트랙에도 일반화되는지가 중요 → 코드와 설정에서 뺌. 21경우 3회 재측정(배율 1.2): 연속 랩 171/180/169 (평균 173.3, 빼기 전 183.7), 10랩 완주 14/15/14, 최고 랩 같음. 줄어든 10랩은 한 번 측정의 흔들림(±20랩) 안.
- **기준 속도 배율 1.2 → 1.5 + 회피 속도 정리 (`guide.real_units` 1, `guide.return_d` 0.2 m, `guide.lookahead` 10 m / `max_range` 10.5 m), 12/10 기본값**: 21경우 3회씩(노이즈 켬): 1.2 연속 랩 평균 173.3, 최고 랩(장애물 1/3/5) 12.85/12.95/13.25초 → 1.5 평균 163.7 (181/149/161), 10.5/11.0/11.4초. 같은 조건 속도 곡선: 1.3 165 / 1.4 155 / 1.6 113~132 / 1.7 91~109랩. 장애물 없이 1.7 = 9.48초, 1.85 이상은 첫 커브에서 미끄러짐. `real_units` 1 = 좁은 틈·회피 경로 속도 제한을 실제 속도 단위로(배율과 무관), `return_d` = 회피 뒤 레이스라인으로 돌아올 때까지 가이드 유지(장애물이 창에서 빠지는 순간 급가속해 다음 커브 벽에 닿던 문제), 10 m 시야 = 장애물을 일찍 보고 미리 감속(1.5 에서 157.5 → 163.7랩).
- **조향 = MPPI 궤적 위 Pure Pursuit** (12/03, pf, 장애물 3개, seed 14개): 연속 랩은 MPPI 조향과 차이 없음(73 대 81, seed마다 나음 5 / 못함 6 / 같음 3). 최고 랩 0.16~0.26초 단축, 조향 방향 전환 100스텝당 11.6 → 1.4회.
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

# (12/10 이전 초안, 제출에 쓰지 않음) 최종 제출 안내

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
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf

# [터미널 2] Race Stack (플래너 SVG-MPPI + 컨트롤러 Pure Pursuit, 기본 설정 svg_mppi_light.yaml)
ros2 launch svg_mppi svg_mppi_launch.xml

# [터미널 3] Race Manager (num_obstacles는 1, 3, 5 중 선택)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=1
```

- 위치추정은 반드시 `pose_source:=pf`입니다(gt는 감점).
- T2는 기본으로 `svg_mppi_light.yaml`을 씁니다(샘플 3000, 스레드 4, 계산 약 20 ms). 다른 설정 파일을 쓰려면 `params:=<yaml 경로>`를 붙입니다.
- 평가 중에는 파라미터를 바꾸지 않습니다. 시뮬레이터와 Race Manager는 수정하지 않았습니다.
- 환경변수는 터미널 3개에서 `ROS_DOMAIN_ID`가 같아야 합니다(기본값 그대로 쓰면 됩니다).

## [변경 사항들]

기본 이미지(`misys:forza_full`) 대비 변경 내용입니다(근거: 이 저장소 Git 기록, `race_stack_changes/particle_filter.diff`).

| 구분 | 위치 | 내용 / 목적 |
|---|---|---|
| 추가 ROS 패키지 | `~/forza_ws/race_stack/svg_mppi` (원본: `svg_mppi/`) | 플래너 SVG-MPPI + 컨트롤러 Pure Pursuit 노드. `/scan`, `/car_state/odom`, `/global_waypoints_scaled` → `/drive`. 주행 중 컨트롤러 전환(MUX) 없음 |
| 추가 외부 코드 | `proj-svg_mppi/` | 공식 SVG-MPPI(kohonda/proj-svg_mppi, MIT, f4fb7b7)를 컴파일 |
| 수정 파일 (공식 코드) | `proj-svg_mppi/src/mppi_controller/include/mppi_controller/common.hpp`, `mpc_base.hpp`, `src/mpc_base.cpp` | 조향 변화율 비용 `common.q_steer_rate` 추가: 예측 조향각 변화율의 제곱에 가중치를 곱해 비용에 더함. 조향 떨림을 줄이려는 실험용 옵션이며, 기본값 0이면 공식 동작과 같음. 본 검증에서 0.01은 랩타임 손실로 채택하지 않아 설정값은 0. 수정 위치는 `[team 8` 주석으로 표시 |
| 수정 파일 | `particle_filter/particle_filter/particle_filter.py` | 오도메트리 이동량을 속도 x 간격으로 계산, 시스템 시계 점프 대응 (pf 위치 순간이동 방지) |
| 추가 도구 | `svg_mppi_exp/tools/`, `configs/`, `analysis/` | 실험·학습·검증, 주행 중 파라미터 적용(`param_scheduler.py`) |
| 추가 파이썬 라이브러리 | `svg_mppi_exp/pylib/` | Optuna 등 (pip 없이 사용하기 위해 포함) |
| 설정 | `svg_mppi/config/svg_mppi.yaml`, `svg_mppi_light.yaml`, `launch/svg_mppi_launch.xml` | SVG-MPPI·PP 파라미터. 실행 파일 기본 설정은 `svg_mppi_light.yaml` |

- 설치: `misys:forza_full` 컨테이너에서 `bash install_final_demo.sh` (root 또는 misys). 하는 일:
  1. apt 패키지 설치(아래 표, 이미 있으면 건너뜀)
  2. 소스 준비: 스크립트가 저장소 안에 있으면 그 저장소, 아니면 GitHub `main`을 `~/2026-ADP-Project`로 받음(`REF=<커밋>`으로 지정 가능)
  3. `proj-svg_mppi` → `~/forza_ws/proj-svg_mppi`, `svg_mppi` → `~/forza_ws/race_stack/svg_mppi`, `race_stack_changes/` → `~/forza_ws/race_stack/` 같은 경로. 바꾸기 전 파일은 `~/forza_ws/backup_final_demo_<시각>/`에 보관
  4. `colcon build --packages-select svg_mppi particle_filter` 후 실행 파일·설정·launch 파일 확인
- 개발 PC에서 저장소 내용을 갱신할 때는 `bash apply_to_pc.sh`를 씁니다(실험 도구까지 `~/shared_dir`에 복사).
- 새로 설치한 apt 패키지(2026-11-12 `apt install`, `misys:forza_full` 대비 `docker diff`·`dpkg-query`로 확인). 실제로 새로 들어간 것은 grid_map 계열과 filters이고, 나머지는 같은 명령에 포함됐지만 이미지에 이미 있었습니다:

  | 패키지 | 버전 | 용도 |
  |---|---|---|
  | `ros-humble-grid-map-core` | 2.0.1-1jammy.20260304.202024 | SVG-MPPI 공식 코드의 지도 자료구조 |
  | `ros-humble-grid-map-ros`, `ros-humble-grid-map-msgs` (+ 의존성 `grid-map-cv`, `filters`) | 2.0.1 / filters 2.2.2 | grid_map ROS 연동 |
  | `ros-humble-ackermann-msgs` | 2.0.2 (이미지에 이미 있음) | `/drive` 메시지 |
  | `libyaml-cpp-dev`, `libeigen3-dev` | 0.7.0 / 3.4.0 (이미지에 이미 있음) | 빌드 |
  | `python3-scipy` | 1.8.0 (이미지에 이미 있음) | 분석 스크립트 |

- pip: 시스템에는 설치하지 않았습니다. 학습용 Optuna와 의존 라이브러리는 `svg_mppi_exp/pylib/`에 포함되어 있습니다(`PYTHONPATH`로 사용, 주행에는 필요 없음).

## [내부 조사가 요구되는 파일들]

| 파일 | 담당자 | 구현 내용 |
|---|---|---|
| `svg_mppi/src/svg_mppi_node.cpp` | 지민혁 (12/14 git blame: 2073줄 모두) | ROS 2 연결 노드: 공식 ROS 1 노드 3개 이식, 가이드 경로 DP, 주행 중 파라미터 변경, 좁은 틈 감속, Pure Pursuit 컨트롤러 |
| `race_stack_changes/particle_filter/particle_filter/particle_filter.py` | 지민혁 (`pose_stamp` 옵션만 국소이) | 오도메트리 이동량 계산 수정 (최종 코드에도 쓰임) |
| `svg_mppi_exp/tools/` (지금 `exp_tools/tools/`) | 지민혁 (`learn_grid.py`, `learn_log.py`, `speed_sweep.py` 는 국소이) | 실험·학습 도구 |

- 12/14 확인: 팀원별 담당은 저장소 맨 위 `README.md` 의 [내부 조사가 요구되는 파일들] 에 있습니다. SVG-MPPI 는 12/10 에 중단해 최종 코드에 포함되지 않았습니다.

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
