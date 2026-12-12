# 2026-ADP-Project (8조, Berlin)

## 최종 주행 코드: Biased-MPPI (12/12 확정)
- 최종 평가에는 [`biased_mppi/`](biased_mppi/)의 Biased-MPPI(B46 설정)를 씁니다. 교수님이 12/11 배포한 공식 평가 설정은 [`final_setting/`](final_setting/)에 있습니다.
- 그전에 시도한 SVG-MPPI와 MPCC는 [`archive/`](archive/)에 기록으로 남겼습니다.

## 지금까지 거쳐 온 과정 (커밋 날짜 기준)
| 기간 | 주행 코드 | 한 일 | 결과와 결정 | 기록 |
|---|---|---|---|---|
| 11/19 ~ 12/10 | SVG-MPPI | 공식 SVG-MPPI 번들로 시작 (PR #1~#21). 장애물·IMU/odom 노이즈 대비 도구, 파티클 필터 위치 추정 안정화, 상황별 파라미터 학습, 헤어핀 회피 가이드, 속도 배율 1.2 → 1.5 | 21경우(장애물 1/3/5 × seed 7) 연속 랩 평균 약 164, 랩당 충돌 약 6%, 최고 랩 약 10.5 / 11.0 / 11.4 s. 붙은 장애물·헤어핀 충돌이 줄지 않아 12/10 회의에서 중단 | [`archive/svg_mppi/`](archive/svg_mppi/) |
| 12/10 ~ 12/11 | 후보 2개 비교: Biased-MPPI / MPCC | 2명씩 맡아 같은 측정 도구(`exp_tools`)로 검증 (PR #24~#29). 팀원별 조사(그래프 플래너, 위치 시계 보정, MPPI → 강화학습 → Residual SAC)도 이때 정리해 올림 (PR #17, #22, #27) | Biased-MPPI B46: 장애물 5개 10랩 18/18 무충돌, 랩당 실패 0.8%. MPCC: 최고 랩은 더 빨랐지만(장애물 5개 9.1~9.3 s) 장애물 5개 랩당 실패 9~13% | [`exp_tools/results/1210_biased/`](exp_tools/results/1210_biased/), [`1211_biased/`](exp_tools/results/1211_biased/), [`archive/mpcc/`](archive/mpcc/), [`archive/members/`](archive/members/) |
| 12/12 ~ | Biased-MPPI 확정 | B46 설정을 기본값으로, 공식 평가 설정 반영 (PR #30), B46 seed별 결과 (PR #31), MPCC 보관 | 최종 평가(12/16) 준비 | [`biased_mppi/`](biased_mppi/), [`B46 실험결과.md`](B46%20실험결과.md) |

## 저장소 구성
| 경로 | 내용 |
|---|---|
| [`biased_mppi/`](biased_mppi/) | 최종 주행 코드: Biased-MPPI ROS 2 패키지 (PR #24, B46 기본 설정 PR #30). 설명: [`biased_mppi/README.md`](biased_mppi/README.md), 실험 기록: [`exp_tools/results/1210_biased/`](exp_tools/results/1210_biased/), [`exp_tools/results/1211_biased/`](exp_tools/results/1211_biased/) |
| [`final_setting/`](final_setting/) | 교수님이 12/11 배포한 공식 평가 설정 파일 5개 (출발 자세 `sim.yaml`, race_manager 세션 채점). race_stack과 같은 경로 구조 (PR #30) |
| [`install_final_demo.sh`](install_final_demo.sh), [`final_demo/`](final_demo/) | 최종 제출용 설치 스크립트, 한 줄 실행 스크립트(`run_demo.sh`), 제출 README (아래 '최종 제출') |
| [`prepare-b46-run.sh`](prepare-b46-run.sh) | WSL에서 장애물 개수와 seed를 주면 컨테이너(`adp-berlin-b46`)에 기본 스택, 파티클 필터 초기 위치, race_manager를 띄우는 주행 준비 스크립트 (컨트롤러는 따로 실행, PR #30) |
| [`B46 실험결과.md`](B46%20실험결과.md) | B46 장애물 5개, 10랩 seed별 결과 (PR #31) |
| [`exp_tools/`](exp_tools/) | 공용 측정 도구와 결과 기록. `tools/run_exp.sh` (1회, `mode=biased_mppi`): 평가 방식 실행, IMU/odom·라이다·장애물 노이즈, 기록. `tools/run_cases.sh`: 장애물 1/3/5 × seed 묶음 실행과 요약 표. `mode=mpcc`는 보관한 MPCC용으로 남아 있음. 12/10에 `svg_mppi_exp/`에서 이름을 바꿈 |
| [`race_stack_changes/`](race_stack_changes/) | 수업 race_stack에서 우리가 고친 파일 (파티클 필터). Biased-MPPI용 |
| [`apply_to_pc.sh`](apply_to_pc.sh) | 컨테이너에 실험 도구(`~/shared_dir/exp_tools`), Biased-MPPI, 팀 파티클 필터를 설치하고 빌드합니다. 컨테이너에 있던 `svg_mppi` 패키지는 백업 폴더로 옮겨집니다 |
| [`archive/svg_mppi/`](archive/svg_mppi/) | 예전 SVG-MPPI 패키지, 공식 코드 수정본, 문서, 학교 PC 안내서 (보관 직전 main = `b1170e9`) |
| [`archive/mpcc/`](archive/mpcc/) | 12/10~12/12 후보였던 MPCC 주행 노드와 실험 기록, 다시 설치하는 방법 (보관 직전 main = `fbaad31`) |
| [`archive/members/`](archive/members/) | 팀원별 조사 작업 기록 (graph_planner, pose_clock_fix, MPPI → 강화학습 → Residual SAC) |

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

### Biased-MPPI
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

### (참고) 보관한 MPCC
- 다시 설치하는 방법은 [`archive/mpcc/README.md`](archive/mpcc/README.md)에 있습니다. MPCC는 원본 파티클 필터 기준이라 Biased-MPPI와 한 컨테이너에 같이 설치하지 않습니다.

## 앞으로 작업하는 방법 (모두 같음)
1. **작업 시작 전에 main을 최신으로 받고 새 브랜치를 만듭니다.** 이전 작업 브랜치에 이어서 하지 않습니다.
   ```bash
   cd ~/shared_dir/2026-ADP-Project
   git checkout main && git pull origin main
   git checkout -b 1213_biased_restart    # 이름: <날짜>_biased_<내용>
   ```
2. **주행 코드는 `biased_mppi/`만 고칩니다.**
   - `archive/`는 기록이므로 고치지 않습니다.
   - 공용 파일(`exp_tools/`, `README.md`, `apply_to_pc.sh`, `race_stack_changes/`, `.gitignore`)을 바꿀 때는 먼저 팀에 알립니다.
   - `exp_tools/`를 고치면 Biased-MPPI로 한 번 돌려 보고 PR을 올립니다 (측정이 깨지지 않게).
3. **커밋은 작게, 각자 자기 계정으로 합니다.** 메시지에 무엇을 왜 바꿨는지와 결과를 한 줄로 씁니다. 예: `헤어핀 S자 정지 수정: ... (장애물 5개 seed 9개 9/9)`
4. **실험 결과는 기록 문서에 남깁니다.** 실행 결과 원본(`runs/`)은 크므로 올리지 않습니다 (`.gitignore`).
   - `exp_tools/results/<날짜>_biased/README.md`, 설정 파일은 `exp_tools/configs/<날짜 폴더>/`
5. **push → PR → 병합**
   ```bash
   git push -u origin 1213_biased_restart
   ```
   - GitHub에서 PR을 엽니다 (base: `main`). 다른 팀원 1명이 확인합니다.
   - 병합은 **Create a merge commit**으로 합니다. Squash/Rebase는 쓰지 않습니다 (작성자의 커밋이 main 기록에 그대로 남아야 개인 평가에 반영됨).
   - 병합 후 다음 작업은 다시 1번부터 합니다.
6. **최종 비교용 결과는 `exp_tools/tools/run_exp.sh`로, 평가와 같은 조건으로 잽니다** (같은 도구·같은 노이즈로 비교)
   - 장애물 1 / 3 / 5개, 최대 10랩 또는 3분, 첫 충돌에서 종료 (자동 복구 없음). 공식 평가는 충돌 후 충돌 지점보다 3 m 이상 뒤로 옮겨 재출발할 수 있지만, 이 도구는 첫 세션만 잽니다
   - 위치는 파티클 필터 (`pose=pf`). 주행 중 GT(차 위치, 장애물 위치·크기) 사용 금지
   - IMU/odom 노이즈 켬: `vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002`
   - 트랙 구간·좌표·웨이포인트 번호별로 값을 따로 정하는 하드코딩 금지 (평가 감점)

## 최종 제출 (12/14)
- 제출 README (공지의 4개 목차): [`final_demo/README.md`](final_demo/README.md). 설치하면 컨테이너의 `/home/misys/README.md` 가 됩니다.
- 설치: `bash install_final_demo.sh` (`misys:forza_full` 컨테이너 안). `biased_mppi`, 팀 파티클 필터, 공식 평가 설정, `~/final_demo/`(실행 스크립트)를 설치·빌드하고
  `/home/misys/` 에 `README.md`, `install_final_demo.sh`, `git_commit_history.txt`(`git log --stat`)를 만듭니다.
- 실행 (조교용, 명령 한 줄): `bash ~/final_demo/run_demo.sh <장애물 수 1|3|5> [seed]`. 시뮬레이터, RViz, PF 초기화, race_manager, Biased-MPPI 를 한 번에 띄우고 `Ctrl+C` 로 모두 끕니다.
- `.mailmap`: `git log`, `git shortlog`, `git blame` 에 GitHub 계정 대신 팀원 이름이 나오게 합니다.
- 예전 SVG-MPPI용 설치 스크립트는 `archive/svg_mppi/install_final_demo.sh`에 있습니다.
