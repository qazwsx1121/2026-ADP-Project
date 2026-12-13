# GT 없는 오도메트리(`odom=model`)로 B59와 T17 비교 (서병수)

교수님 공지는 주행 중 `/car_state/odom_GT` 등 Ground Truth 사용을 감점 요소로 둔다. 팀 기본 방식(EKF)은 수업 기본 설정 `ekf_sim.yaml`(79번째 줄)이
`/car_state/odom_GT`의 속도(vx, vy)를 입력으로 받는다. 이 입력 없이도 같은 주행 노드가 돌아가는지 보려고, EKF를 끄고 **주행 명령과 IMU로 속도·방향을 계산하는 방식**으로
같은 시험을 돌렸다. 팀 코드와 기본 설정은 바꾸지 않았다. 아래 결과는 팀의 EKF 결과(`../T17_42seeds.md`, `../../1213_final/README.md`)와 환경이 달라 합쳐서 읽으면 안 된다.

## 오도메트리를 계산하는 방법
코드: `race_stack/stack_master/stack_master/berlin_model_odom.py` (작성: 서병수). 이 폴더의 `race_stack/` 아래 파일 3개(`berlin_model_odom.py`, `berlin_start.py`, `berlin_sim_launch.xml`)가 전부다.
세 파일 모두 서병수가 MPCC용으로 만들어 12/10에 올렸고(커밋 4792e24), 지금은 `archive/mpcc/berlin_mpcc/race_stack/` 아래에도 같은 내용이 있다.

### 작성 이력 확인 방법
`archive/`로 옮겨진 파일은 경로만 `git log`하면 이동 커밋(지민혁)만 보인다. 이동 전 이력까지 보려면 `--follow`를 쓴다.
```bash
git log --follow --format='%h %an %ad %s' --date=short -- \
  archive/mpcc/berlin_mpcc/race_stack/stack_master/stack_master/berlin_model_odom.py
```
결과는 아래 3개 커밋이다 (`berlin_start.py`, `berlin_sim_launch.xml`도 같다).
| 커밋 | 작성자 | 날짜 | 내용 |
|---|---|---|---|
| 4792e24 | 서병수 | 12/10 | 파일 최초 추가 ("Berlin MPCC 주행 노드와 장애물 회피 추가") |
| 2c21b0a | 지민혁 | 12/10 | `berlin_mpcc/`로 폴더 이동 (내용 변경 없음) |
| 84ffa41 | 지민혁 | 12/12 | `archive/mpcc/`로 폴더 이동 (내용 변경 없음) |
`git blame --follow`도 같은 방식으로 줄 단위 작성자를 보여 준다. 이 폴더(`gtfree_odom/race_stack/`)의 사본은 서병수가 이번 PR(#40)에서 추가한 것이다.
- 입력은 우리 노드가 내는 `/drive` 명령과 IMU(`/vesc/sensors/imu/raw`)의 각속도 z뿐이다. GT 토픽은 구독하지 않는다.
- **속도**: 명령 속도를 시뮬레이터가 쓰는 속도 제어기 모델에 통과시킨다. `accel = kp * (v_cmd - v)`(가속 `kp = 10 a_max / v_max`, 감속 `kp = 10 a_max / -v_min`),
  `[-a_max, a_max * min(1, v_switch / v)]`로 제한. 상수는 `stack_master/config/SIM/sim_params.yaml`에서 읽는다. 0.5초 동안 새 명령이 없으면 0으로 제동한다.
- **방향과 위치**: 방향은 IMU 각속도 z를 적분하고, 위치는 속도와 방향을 적분한다. 결과를 `/early_fusion/odom`(EKF 출력과 같은 토픽과 메시지)으로 낸다.
- **후진**: 명령 속도를 `max(v, 0)`으로 자르므로 이 오도메트리는 후진을 표현하지 않는다.
- 이 값이 파티클 필터의 모션 입력이 되고, 위치는 라이다와 지도로 정한다. 출발 자세는 `berlin_start.py`가 `sim.yaml`로 맞춘다.

## 적용 방법 (수업 컨테이너의 `~/forza_ws/race_stack`에)
필요한 파일은 이 폴더의 `race_stack/` 아래 3개와, 기존 파일 4개의 작은 수정이다.
```bash
RS=~/forza_ws/race_stack
D=<저장소 루트>/exp_tools/results/1213_biased_byeongdsu/gtfree_odom/race_stack
cp $D/stack_master/stack_master/berlin_model_odom.py $D/stack_master/stack_master/berlin_start.py $RS/stack_master/stack_master/
cp $D/stack_master/launch/berlin_sim_launch.xml $RS/stack_master/launch/
```
기존 파일 수정 (`archive/mpcc/berlin_mpcc/race_stack/race_stack.diff`에 모두 들어 있다. 그 diff는 파일을 더 많이 고치므로 아래만 직접 해도 된다):
1. `stack_master/setup.py`의 `console_scripts`에 `'berlin_start = stack_master.berlin_start:main'`, `'berlin_model_odom = stack_master.berlin_model_odom:main'`을 더한다.
2. `stack_master/launch/base_system_launch.xml`에 인자 `use_ekf`(기본 true), `ekf_odom_topic`(기본 `/car_state/odom_GT`), `pf_initialpose_topic`(기본 `/initialpose`)를 더하고 하위 launch에 그대로 넘긴다.
3. `utilities/nodes/frenet_odom_republisher/launch/frenet_odom_republisher_launch.xml`에 같은 인자 3개를 더하고, EKF를 띄우는 `include`에 `if="$(var use_ekf)"`를 붙여 `use_ekf=false`면 EKF가 뜨지 않게 한다. EKF에는 `ekf_odom_topic`을 넘기고, 파티클 필터 `include`는 `/initialpose`를 `pf_initialpose_topic`으로 바꿔 받게 한다(PF만 초기화하고 시뮬레이터 차는 옮기지 않기 위해, `berlin_start`가 쓴다).
   `state_estimation/launch/ekf_launch.py`에는 `ekf_odom_topic` 인자(기본 `/car_state/odom_GT`)를 선언하고 `odom0`에 그 값을 넣는다. EKF 방식의 기본 동작은 그대로다.
- 기본값은 지금의 EKF 방식 그대로라서, 적용해도 `use_ekf`를 끄지 않으면 동작이 달라지지 않는다.
- `race_stack.diff` 안의 `particle_filter.py` 수정은 `race_stack_changes/particle_filter.diff`와 내용이 다르다. 두 개를 함께 적용할 때는 확인이 필요하다.

빌드:
```bash
cd $RS && source /opt/ros/humble/setup.bash && colcon build --packages-select stack_master state_estimation frenet_odom_republisher
source install/setup.bash
```
수업 컨테이너는 복사 방식 설치라서 위 3개를 모두 다시 빌드해야 수정이 반영된다.

실행(터미널 2개, 모두 `~/forza_ws/race_stack`에서 `source install/setup.bash` 후):
```bash
# 터미널 1: 시뮬레이터 + 위치 추정 (EKF 끔, berlin_model_odom, 출발 자세는 sim.yaml)
ros2 launch stack_master berlin_sim_launch.xml
# 터미널 2: Biased-MPPI 주행 노드 (터미널 1에서 berlin_start 가 끝난 뒤)
ros2 launch biased_mppi biased_mppi_launch.xml
```
`run_exp.sh`로 돌릴 때는 아래 "실행 방법"의 패치를 적용하고 `odom=model`을 준다. 위 수동 실행은 이 세션에서 직접 돌려 확인하지 않았고, 시험은 모두 `run_exp.sh`로 했다.

## 실행 방법
`exp_tools/tools/run_exp.sh`에 `odom=ekf|model` 옵션을 더하는 패치 `run_exp_odom_model.patch`를 첨부했다(원본 `run_exp.sh`에 `patch --dry-run`으로 적용됨을 확인).
공용 파일이라 직접 고치지 않았고, 팀이 동의하면 적용한다. `odom=model`은 `mode=mpcc`가 쓰던 시작 방식(`berlin_sim_launch.xml`)을 `mode=biased_mppi`에도 쓰게 한다.
```
# 저장소 루트에서 (run_exp.sh 에 패치를 적용한 뒤)
patch exp_tools/tools/run_exp.sh < exp_tools/results/1213_biased_byeongdsu/gtfree_odom/run_exp_odom_model.patch
exp_tools/tools/run_exp.sh mode=biased_mppi odom=model params=<설정> obs=5 seed=47 eval=1 \
    vnoise=0.1 vscale=0.05 gnoise=0.04 gbias=0.02 ynoise=0.02 ydrift=0.004 nseed=1
```
- `odom=model`은 `pose=pf`에서만 동작한다.
- 이 방식에서는 `vnoise`와 `vscale`(odom 속도 노이즈)이 영향이 없다. 속도를 측정하지 않고 명령에서 계산하기 때문이다. 영향이 있는 것은 IMU 쪽 `gnoise`, `gbias`, `ynoise`, `ydrift`뿐이다.

## 시험 조건
- 장애물 1, 3, 5개, 시드당 1회, `eval=1`(첫 충돌에서 종료), 최대 10랩 또는 180초.
- IMU 노이즈는 팀 값의 약 2배: `vnoise 0.1 vscale 0.05 gnoise 0.04 gbias 0.02 ynoise 0.02 ydrift 0.004`.
- 설정: B59는 `main`의 기본값, T17은 `../configs/T17_k2000.yaml`(B59와 `brake_decel` 6→8, `min_speed` -0.4→0.0, `collision_radius` 0.17→0.16만 다름).
- 시드 41~60은 두 설정이 같은 시드다. "어려운 시드 10개"(23, 26, 28, 22, 32, 33, 304, 306, 2026, 7)도 같은 시드다.
- 원본 행: `results.tsv`(열: 태그, 장애물, 시드, 랩, 충돌, 최고 랩, 랩 중앙값, 합계 시간, 메모). `../results.tsv`의 `T17_fin_*`, `T17_k2000_h` 행과 같은 내용이다.

## 결과
| 묶음 | 장애물 | 시드 | 완주(10랩) | 랩 중앙값 | 최고 랩 |
|---|---|---|---|---|---|
| T17 | 5 | 41~60 | 18/20 | 10.11 s | 9.51 s |
| T17 | 3 | 41~60 | 16/20 | 9.88 s | 9.49 s |
| T17 | 1 | 41~60 | 19/20 | 9.63 s | 9.38 s |
| B59 | 5 | 41~60 | 18/20 | 10.59 s | 9.91 s |
| B59 | 3 | 15개 | 15/15 | 10.34 s | 9.86 s |
| T17 | 5 | 어려운 10개 | 7/10 | 10.09 s | 9.62 s |
| B59 | 5 | 어려운 10개 | 6/10 | 10.56 s | 10.00 s |

- 장애물 5개, 시드 41~60: 완주 수가 같고(18/20), T17의 랩 중앙값이 약 0.5초 짧다.
- 어려운 10개: T17 7/10, B59 6/10. 랩 중앙값은 T17이 0.47초 짧다.
- B59 장애물 3개는 15개만 돌려서 T17(20개)과 시드 수가 다르다. 직접 비교하지 않는다.

## 팀원 지정 42개 시드, 팀 노이즈(1배) 결과
위 표와 달리 노이즈를 팀 README 값 그대로(1배) 쓴 시험이다 (`vnoise=0.05 vscale=0.03 gnoise=0.02 gbias=0.01 ynoise=0.01 ydrift=0.002 nseed=1`).
이 방식에서 `vnoise`, `vscale`은 영향이 없고 IMU 쪽 값만 영향이 있다. 장애물 5개, 시드당 1회. 원본: `../results.tsv`의 `T17G_*` 행. 시드별 비교는 `../42seeds_compare.md`.
| 환경 | 10랩 완주 (42개) |
|---|---|
| T17, GT 없음 (`odom=model`) | **32/42** (collision 10/10, hard 6/12, 급커브 3/4, 개선여지 13/16) |
| T17, EKF | 28/42 |
| B59NR, EKF | 31/42 |
- GT 없는 쪽만 완주한 시드: 2167, 2104, 2080, 2064, 3087, 2151, 2125, 1066. EKF 쪽만 완주한 시드: 3026, 2066, 2183, 2030. 둘 다 실패: 3091, 2175, 2012, 1100, 1076, 1007.
- 둘 다 완주한 24개 시드의 랩 중앙값 평균은 GT 없음 10.08초, EKF 10.25초이고 최고 랩 평균은 9.71초, 9.87초다.
- 실패 10개 중 충돌 기록이 있는 것은 2030(장애물, s=8.1)과 1007(벽, s=19.0)뿐이고, 나머지는 충돌 기록 없이 멈추거나 랩이 늘지 않았다. 정지 위치는 분석하지 않았다.
- 같은 시드에서 갈린 시드가 많고(8개와 4개) 시드당 1회라서, GT 없는 방식이 EKF 방식보다 낫다고 말할 수 없다.

장애물 3개와 1개 (시드 301~310, 같은 노이즈): 3개 9/10(랩 중앙값 9.98초, 최고 랩 9.57초), 1개 8/10(9.66초, 9.41초). 같은 시드의 EKF 방식은 3개 8/10, 1개 10/10이었다.
1개 조건의 실패 2건(302, 309; 309는 벽 충돌)은 EKF 방식에는 없던 것이고 원인을 보지 않았다.

세션(충돌 후 재출발) 시험, 장애물 5개, 시드 47 52 46 23 41 42: 5개는 10랩 완주, 시드 23은 5랩이다. 원본 `../sess_results.tsv`
(열: 태그, 장애물, 시드, 최대 랩 수, 최고 랩, 세션 수, 충돌 수, 사람 이동 횟수, 세션별 "랩 수:종료 사유"). 같은 시험의 EKF 방식(`T17E_sess`)도 같은 파일에 있다.

## 한계
- 시드당 1회이고 완주 수 차이가 1~2개라 통계적으로 확정할 수 없다.
- 노이즈가 팀 값의 2배이고 위치 추정이 팀 방식과 달라 팀의 EKF 결과와 합치지 않는다.
- 출발 직후 시뮬레이터가 첫 명령을 놓치면 파티클 필터가 틀어져 0랩으로 끝나는 경우가 있었다(60개 중 2개). 팀의 EKF 방식에서는 보지 못했다.
- 이 방식은 시뮬레이터의 속도 제어기 상수(`sim_params.yaml`)에 의존한다. 실차에는 맞지 않는다.
- 교수님이 평가 때 오도메트리 센서 노이즈를 어떻게 넣는지 모르므로, 이 방식의 노이즈 영향은 IMU 쪽만 확인했다.
