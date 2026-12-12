> **[12/12 보관]** 8조는 12/12에 최종 평가 주행 코드를 Biased-MPPI(`biased_mppi/`)로 정했습니다. 이 폴더(`archive/mpcc/`)는 12/10~12/12에 후보로 시험한 MPCC를 기록으로 남긴 것입니다.
> - 보관 직전 main의 마지막 커밋은 `fbaad31`입니다. 그 시점의 전체 파일은 `git checkout fbaad31`로 볼 수 있습니다.
> - 옮긴 문서 안의 경로는 옮기기 전 기준입니다. `berlin_mpcc/...`는 이 폴더의 [`berlin_mpcc/`](berlin_mpcc/), `exp_tools/results/<날짜>_mpcc/`는 이 폴더의 [`results/`](results/)입니다.
> - 측정 도구 `exp_tools/tools/run_exp.sh`, `run_cases.sh`의 `mode=mpcc`는 지우지 않았습니다. `mode=mpcc`를 줄 때만 동작하므로 Biased-MPPI 측정에는 영향이 없습니다.

# MPCC (12/10~12/12 후보, 담당 서병수·지민혁)

- CasADi + IPOPT로 매 0.05 s(20 Hz)마다 30단계(1.5 s) 앞을 최적화하는 MPCC(Model Predictive Contouring Control) 주행 노드입니다.
- 라이다로 장애물을 잡고, 장애물마다 왼쪽/오른쪽 통과 방향을 정해 그 옆 통로를 최적화 제약으로 넣습니다.
- 자세한 설명: [`berlin_mpcc/README.md`](berlin_mpcc/README.md)

## 폴더
| 경로 | 내용 |
|---|---|
| [`berlin_mpcc/`](berlin_mpcc/) | 주행 노드(`mpcc_node.py`), MPCC(`mpcc.py`), 장애물 인식·통과 방향(`obstacles.py`), 오프라인 시뮬레이터, race_stack 패치(`race_stack/`), 결과 원본(`results/`), 도구(`tools/`). 보관 전 저장소 루트 `berlin_mpcc/` (PR #25, #28, #29) |
| [`results/1211_mpcc/`](results/1211_mpcc/README.md) | 지민혁 12/11: `exp_tools` 첫 측정, 출발 직후 충돌(출발 대기 1.5 s로 해결), s46 통과 방향 오류(모든 쌍 검사로 해결), 붙은 장애물 실패 원인(계산 지연) 분석, 공식 설정 교차 측정 |
| [`results/1212_mpcc/`](results/1212_mpcc/README.md) | 서병수 12/11~12/12: v19 → v31 → v32 채택, v33~v50 기각, 충돌 구간·계산 지연 분석, 재출발 대응 |

## 결과와 중단 이유
| | MPCC | Biased-MPPI B46 (팀원 측정) |
|---|---|---|
| 장애물 5개 랩당 실패 (실패 / (완주 랩 + 실패)) | 12.7% (기본) / 9.3% (`BERLIN_ROOM_WEIGHT=3.0`), 지민혁 `exp_tools` 공식 설정 46쌍 | 0.8% (50랩 실행, 6 / 764) |
| 장애물 5개 10랩 무충돌 | 위 실패율로 계산하면 약 26% / 38%. 서병수 v32: 14/20, 9/20 (seed 301~340) | 18/18 |
| 최고 랩 | 장애물 1 / 3 / 5개: 7.9 / 8.5 / 9.1~9.3 s | 9.82 s |

- Biased-MPPI 수치는 12/11 공식 출발 위치가 나오기 전의 측정입니다. 서병수 v32 수치는 작성자 PC 도구로 잰 값입니다.
- MPCC는 최고 랩이 가장 빨랐지만, 장애물이 붙어 있는 곳에서 자주 충돌했습니다. 평가 점수의 절반인 연속 랩 수에서 크게 불리해서 Biased-MPPI를 골랐습니다.
- 충돌의 주된 원인은 계산 지연입니다. 장애물 근처에서는 IPOPT 계산이 50~100회 반복(100~290 ms)으로 길어져 계획이 늦게 적용됩니다. 오프라인 시뮬레이터에 ROS 수준의 계산 지연을 넣으면 ROS 충돌 11건 중 10건이 재현됩니다 ([`results/1211_mpcc/`](results/1211_mpcc/README.md)).
- 다시 잡는다면 이 계산 반복을 줄이는 것이 핵심입니다. 통과 방향 비용 조정만으로는 오프라인 충돌이 약 16% 줄어드는 데 그쳤습니다.

## main에 들어가지 않은 MPCC 작업
- `origin/1211_mpcc` (국소이): 팀원 MPCC 작업본 M1과 추가 실험 O1~R2 (장애물 5개 10랩 11/16)

## 다시 설치하려면
아래 순서는 12/10 지민혁 PC의 수업 컨테이너에서 실행해 확인했습니다 (`apply_to_pc.sh`를 돌린 적이 있는 PC). 보관하면서 경로만 `archive/mpcc/` 기준으로 바꿨습니다. 원본 설명: [`berlin_mpcc/README.md`](berlin_mpcc/README.md)
```bash
cd ~/shared_dir/2026-ADP-Project
RS=~/forza_ws/race_stack

# 0) 지금 race_stack 상태 백업 (되돌릴 때: git -C $RS checkout -- . 후 백업 파일 복사)
mkdir -p ~/shared_dir/race_stack_backup && git -C $RS diff > ~/shared_dir/race_stack_backup/before_mpcc.diff

# 1) (apply_to_pc.sh 를 돌린 적이 있는 PC만) 팀 파티클 필터를 원본으로 되돌림
#    MPCC의 race_stack.diff 는 원본 파티클 필터 기준이라, 팀 수정본 위에서는 git apply 가 실패합니다
git -C $RS checkout -- particle_filter/particle_filter/particle_filter.py

# 2) 파일 복사 + race_stack 패치
cp -r archive/mpcc/berlin_mpcc/berlin_mpcc $RS/planner/local_planners/
cp archive/mpcc/berlin_mpcc/race_stack/stack_master/launch/*.xml $RS/stack_master/launch/
cp archive/mpcc/berlin_mpcc/race_stack/stack_master/stack_master/*.py $RS/stack_master/stack_master/
cd $RS && git apply ~/shared_dir/2026-ADP-Project/archive/mpcc/berlin_mpcc/race_stack/race_stack.diff

# 3) 빌드: 패치가 고친 패키지 4개를 모두 다시 빌드 (--symlink-install 쓰지 않음)
#    컨테이너의 race_stack 은 복사 방식으로 설치되어 있어서, stack_master 만 빌드하면 EKF 끄기·파티클 필터 수정이 반영되지 않습니다
python3 -c "import casadi" 2>/dev/null || pip3 install --user casadi==3.8.2
source /opt/ros/humble/setup.bash && source $RS/install/setup.bash
cd $RS && colcon build --packages-select stack_master particle_filter frenet_odom_republisher state_estimation
cd $RS/planner/local_planners/berlin_mpcc && python3 build_solver.py    # 솔버 사전 컴파일 (약 2분)

# 4) 실험 도구 링크 (저장소 폴더를 그대로 씀)
ln -s ~/shared_dir/2026-ADP-Project/exp_tools ~/shared_dir/exp_tools
```
```bash
# 시험 1회 (장애물 3개, 평가 방식 10랩, 최고 속도 8 m/s)
source ~/forza_ws/race_stack/install/setup.bash
bash ~/shared_dir/exp_tools/tools/run_exp.sh first mode=mpcc obs=3 seed=2026 eval=1 dur=180 maxlaps=10 gui=1 stall=10

# 묶음 실행: 장애물 1/3/5 x seed 7개 = 21경우, IMU/odom 노이즈 켬, 끝에 요약 표
bash ~/shared_dir/exp_tools/tools/run_cases.sh tag=mB mode=mpcc extra="stall=10"
```
- `mode=mpcc`는 `berlin_sim_launch.xml`(시뮬 + 파티클 필터, EKF 끔, 명령·IMU odom, 출발 위치 `berlin_start`)과 `berlin_mpcc_launch.xml`을 띄웁니다. 노이즈는 MPCC 입력 토픽으로 연결됩니다 (IMU, 라이다). odom 노이즈는 MPCC가 시뮬레이터 odom을 쓰지 않아서 영향이 없습니다
- MPCC 노드는 켜진 뒤 PF 위치·라이다·IMU가 1.5초 동안 계속 들어온 다음 출발합니다 (환경변수 `BERLIN_START_SETTLE`, 0이면 끔). 시뮬레이터가 새 노드를 늦게(0.6~0.8초) 인식해 첫 명령이 버려지면 PF가 1.3~1.5 m 틀어진 채 출발하던 문제 때문입니다 (12/11: 21경우 중 5경우 출발 직후 충돌 -> 0)
- 손으로 띄울 때는 터미널 3개: `berlin_sim_launch.xml`, `berlin_mpcc_launch.xml`, race_manager ([`berlin_mpcc/README.md`](berlin_mpcc/README.md)의 "실행")
- 12/10까지의 결과(`berlin_mpcc/results/`)는 작성자 PC의 도구로 잰 값입니다. 앞으로 비교용 숫자는 `exp_tools`로 잽니다
- 빠른 개발용 오프라인 시뮬레이터(`berlin_mpcc/berlin_mpcc/sim_offline*.py`, `batch_offline.py`)와 장애물 배치 생성(`berlin_mpcc/tools/gen_layouts.py`, `sched_dev20.json`)은 그대로 씁니다
- 한 컨테이너에는 한 후보의 race_stack 수정만 적용합니다. 두 후보는 파티클 필터 수정이 서로 다릅니다
