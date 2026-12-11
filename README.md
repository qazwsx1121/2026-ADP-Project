# 2026-ADP-Project (8조, Berlin)

## 12/10 회의 결정
- 지금까지 쓰던 SVG-MPPI는 쓰지 않습니다. 예전 시도와 결과는 [`archive/`](archive/)에 기록으로 남겼습니다.
- 후보 2개를 2명씩 맡아 시뮬레이션으로 검증하고 고칩니다. 최종 평가에는 둘 중 하나만 씁니다 (플래너 1개 + 컨트롤러 1개 규칙).

| 후보 | 담당 | 고치는 폴더 |
|---|---|---|
| Biased-MPPI | 국소이, 이해담 | `biased_mppi/` |
| MPCC | 서병수, 지민혁 | `berlin_mpcc/` |
| (공용) 측정 도구 | 모두 | `exp_tools/` — 두 후보를 같은 조건으로 재는 도구 |

## 저장소 구성
| 경로 | 내용 |
|---|---|
| [`biased_mppi/`](biased_mppi/) | 후보 1: Biased-MPPI ROS 2 패키지 (PR #24). 설명: [`biased_mppi/README.md`](biased_mppi/README.md), 실험 기록: [`exp_tools/results/1210_biased/`](exp_tools/results/1210_biased/) |
| [`berlin_mpcc/`](berlin_mpcc/) | 후보 2: Berlin MPCC 주행 노드 (PR #25). 설치·실행·결과: [`berlin_mpcc/README.md`](berlin_mpcc/README.md) |
| [`exp_tools/`](exp_tools/) | 두 후보 공용 측정 도구와 결과 기록. `tools/run_exp.sh` (1회, `mode=biased_mppi` / `mode=mpcc`): 평가 방식 실행, IMU/odom·라이다·장애물 노이즈, 기록. `tools/run_cases.sh`: 장애물 1/3/5 × seed 묶음 실행과 요약 표. 12/10에 `svg_mppi_exp/`에서 이름을 바꿈 |
| [`race_stack_changes/`](race_stack_changes/) | 수업 race_stack에서 우리가 고친 파일 (파티클 필터). Biased-MPPI용 |
| [`apply_to_pc.sh`](apply_to_pc.sh) | 컨테이너에 실험 도구(`~/shared_dir/exp_tools`), Biased-MPPI, 팀 파티클 필터를 설치하고 빌드합니다. 컨테이너에 있던 `svg_mppi` 패키지는 백업 폴더로 옮겨집니다 |
| [`archive/svg_mppi/`](archive/svg_mppi/) | 예전 SVG-MPPI 패키지, 공식 코드 수정본, 문서, 학교 PC 안내서 (보관 직전 main = `b1170e9`) |
| [`archive/members/`](archive/members/) | 팀원별 조사 작업 기록 (graph_planner, pose_clock_fix) |

## 처음 시작 (한 번만, 컨테이너 터미널 misys@)

### 공통: 저장소 받기
```bash
cd ~/shared_dir
git clone https://github.com/qazwsx1121/2026-ADP-Project.git    # 이미 있으면 생략
cd ~/shared_dir/2026-ADP-Project
git checkout main && git pull origin main

# 커밋에 내 GitHub 계정이 찍히도록 (개인 평가는 커밋 기록으로 봅니다). GitHub에 등록한 이메일을 씁니다
git config user.name  "<GitHub 아이디>"
git config user.email "<GitHub에 등록한 이메일>"
```

### Biased-MPPI 담당 (국소이, 이해담)
```bash
bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh     # exp_tools 복사 + biased_mppi·팀 파티클 필터 설치 + 빌드
source ~/forza_ws/race_stack/install/setup.bash

# 시험 1회 (장애물 3개, 평가 방식 10랩). 기존 Biased 실험은 PF_STAMP_SCAN=2 로 돌렸습니다
PF_STAMP_SCAN=2 bash ~/shared_dir/exp_tools/tools/run_exp.sh first mode=biased_mppi obs=3 seed=2026 eval=1 dur=180 maxlaps=10 pose=pf gui=1

# 묶음 실행: 장애물 1/3/5 x seed 7개 = 21경우, IMU/odom 노이즈 켬, 끝에 요약 표 (약 1~1.5시간)
PF_STAMP_SCAN=2 bash ~/shared_dir/exp_tools/tools/run_cases.sh tag=bB mode=biased_mppi
```
- 결과: `~/shared_dir/exp_tools/runs/<날짜_시간>_first/`
- 알고리즘·설정 설명: [`biased_mppi/README.md`](biased_mppi/README.md), 지금까지의 실험: [`exp_tools/results/1210_biased/README.md`](exp_tools/results/1210_biased/README.md)
- 저장소 폴더를 `~/shared_dir/exp_tools`로 링크해 쓰던 PC는 `ln -s ~/shared_dir/2026-ADP-Project/exp_tools ~/shared_dir/exp_tools`로 링크를 새로 만듭니다 (예전 `~/shared_dir/svg_mppi_exp/runs`의 결과는 그대로 남음)

### MPCC 담당 (서병수, 지민혁)
아래 순서는 12/10 지민혁 PC의 수업 컨테이너에서 실행해 확인했습니다 (`apply_to_pc.sh`를 돌린 적이 있는 PC). 원본 설명: [`berlin_mpcc/README.md`](berlin_mpcc/README.md)
```bash
cd ~/shared_dir/2026-ADP-Project
RS=~/forza_ws/race_stack

# 0) 지금 race_stack 상태 백업 (되돌릴 때: git -C $RS checkout -- . 후 백업 파일 복사)
mkdir -p ~/shared_dir/race_stack_backup && git -C $RS diff > ~/shared_dir/race_stack_backup/before_mpcc.diff

# 1) (apply_to_pc.sh 를 돌린 적이 있는 PC만) 팀 파티클 필터를 원본으로 되돌림
#    MPCC의 race_stack.diff 는 원본 파티클 필터 기준이라, 팀 수정본 위에서는 git apply 가 실패합니다
git -C $RS checkout -- particle_filter/particle_filter/particle_filter.py

# 2) 파일 복사 + race_stack 패치
cp -r berlin_mpcc/berlin_mpcc $RS/planner/local_planners/
cp berlin_mpcc/race_stack/stack_master/launch/*.xml $RS/stack_master/launch/
cp berlin_mpcc/race_stack/stack_master/stack_master/*.py $RS/stack_master/stack_master/
cd $RS && git apply ~/shared_dir/2026-ADP-Project/berlin_mpcc/race_stack/race_stack.diff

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

## 앞으로 작업하는 방법 (모두 같음)
1. **작업 시작 전에 main을 최신으로 받고 새 브랜치를 만듭니다.** 이전 작업 브랜치에 이어서 하지 않습니다.
   ```bash
   cd ~/shared_dir/2026-ADP-Project
   git checkout main && git pull origin main
   git checkout -b 1211_mpcc_obs5        # 이름: <날짜>_<biased|mpcc>_<내용>
   ```
2. **자기 후보 폴더만 고칩니다.** Biased-MPPI는 `biased_mppi/`, MPCC는 `berlin_mpcc/`입니다.
   - `archive/`는 기록이므로 고치지 않습니다.
   - 공용 파일(`exp_tools/`, `README.md`, `apply_to_pc.sh`, `race_stack_changes/`, `.gitignore`)을 바꿀 때는 먼저 팀에 알립니다.
   - `exp_tools/`를 고치면 두 후보 모두 한 번씩 돌려 보고 PR을 올립니다 (한쪽 실행이 깨지지 않게).
3. **커밋은 작게, 각자 자기 계정으로 합니다.** 메시지에 무엇을 왜 바꿨는지와 결과를 한 줄로 씁니다. 예: `헤어핀 S자 정지 수정: ... (장애물 5개 seed 9개 9/9)`
4. **실험 결과는 기록 문서에 남깁니다.** 실행 결과 원본(`runs/`)은 크므로 올리지 않습니다 (`.gitignore`).
   - Biased-MPPI: `exp_tools/results/<날짜>_biased/README.md`, 설정 파일은 `exp_tools/configs/<날짜 폴더>/`
   - MPCC: `exp_tools/results/<날짜>_mpcc/README.md`
5. **push → PR → 병합**
   ```bash
   git push -u origin 1211_mpcc_obs5
   ```
   - GitHub에서 PR을 엽니다 (base: `main`). 같은 후보를 맡은 다른 1명이 확인합니다.
   - 병합은 **Create a merge commit**으로 합니다. Squash/Rebase는 쓰지 않습니다 (작성자의 커밋이 main 기록에 그대로 남아야 개인 평가에 반영됨).
   - 병합 후 다음 작업은 다시 1번부터 합니다.
6. **최종 비교용 결과는 `exp_tools/tools/run_exp.sh`로, 평가와 같은 조건으로 잽니다** (두 후보를 같은 도구·같은 노이즈로 비교)
   - 장애물 1 / 3 / 5개, 최대 10랩 또는 3분, 첫 충돌에서 종료 (자동 복구 없음)
   - 위치는 파티클 필터 (`pose=pf`). 주행 중 GT(차 위치, 장애물 위치·크기) 사용 금지
   - IMU/odom 노이즈 켬: `vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002` (MPCC는 시뮬레이터 odom을 쓰지 않으므로 IMU 노이즈만 영향)
   - 트랙 구간·좌표·웨이포인트 번호별로 값을 따로 정하는 하드코딩 금지 (평가 감점)

## 최종 제출 (12/14)
- 최종 후보를 고른 뒤 `install_final_demo.sh`, 루트 README 평가 항목, `git_commit_history.txt`를 새로 씁니다.
- 예전 SVG-MPPI용 설치 스크립트는 `archive/svg_mppi/install_final_demo.sh`에 있습니다.
