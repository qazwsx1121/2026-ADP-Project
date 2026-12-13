# GT 없는 오도메트리(`odom=model`)로 B59와 T17 비교 (서병수)

교수님 공지는 주행 중 `/car_state/odom_GT` 등 Ground Truth 사용을 감점 요소로 둔다. 팀 기본 방식(EKF)은 수업 기본 설정 `ekf_sim.yaml`(79번째 줄)이
`/car_state/odom_GT`의 속도(vx, vy)를 입력으로 받는다. 이 입력 없이도 같은 주행 노드가 돌아가는지 보려고, EKF를 끄고 **주행 명령과 IMU로 속도·방향을 계산하는 방식**으로
같은 시험을 돌렸다. 팀 코드와 기본 설정은 바꾸지 않았다. 아래 결과는 팀의 EKF 결과(`../T17_42seeds.md`, `../../1213_final/README.md`)와 환경이 달라 합쳐서 읽으면 안 된다.

## 오도메트리를 계산하는 방법
코드: `archive/mpcc/berlin_mpcc/race_stack/stack_master/stack_master/berlin_model_odom.py` (담당: 서병수, MPCC 때 작성. 이번에 내용은 바꾸지 않았다).
- 입력은 우리 노드가 내는 `/drive` 명령과 IMU(`/vesc/sensors/imu/raw`)의 각속도 z뿐이다. GT 토픽은 구독하지 않는다.
- **속도**: 명령 속도를 시뮬레이터가 쓰는 속도 제어기 모델에 통과시킨다. `accel = kp * (v_cmd - v)`(가속 `kp = 10 a_max / v_max`, 감속 `kp = 10 a_max / -v_min`),
  `[-a_max, a_max * min(1, v_switch / v)]`로 제한. 상수는 `stack_master/config/SIM/sim_params.yaml`에서 읽는다. 0.5초 동안 새 명령이 없으면 0으로 제동한다.
- **방향과 위치**: 방향은 IMU 각속도 z를 적분하고, 위치는 속도와 방향을 적분한다. 결과를 `/early_fusion/odom`(EKF 출력과 같은 토픽과 메시지)으로 낸다.
- **후진**: 명령 속도를 `max(v, 0)`으로 자르므로 이 오도메트리는 후진을 표현하지 않는다.
- 이 값이 파티클 필터의 모션 입력이 되고, 위치는 라이다와 지도로 정한다. 출발 자세는 `berlin_start.py`가 `sim.yaml`로 맞춘다.
- 그 밖의 파일(`berlin_sim_launch.xml`, `berlin_start.py`, `berlin_sensor_odom.py`)도 같은 폴더 `archive/mpcc/berlin_mpcc/race_stack/` 아래에 이미 있다.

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

## 한계
- 시드당 1회이고 완주 수 차이가 1~2개라 통계적으로 확정할 수 없다.
- 노이즈가 팀 값의 2배이고 위치 추정이 팀 방식과 달라 팀의 EKF 결과와 합치지 않는다.
- 출발 직후 시뮬레이터가 첫 명령을 놓치면 파티클 필터가 틀어져 0랩으로 끝나는 경우가 있었다(60개 중 2개). 팀의 EKF 방식에서는 보지 못했다.
- 이 방식은 시뮬레이터의 속도 제어기 상수(`sim_params.yaml`)에 의존한다. 실차에는 맞지 않는다.
- 교수님이 평가 때 오도메트리 센서 노이즈를 어떻게 넣는지 모르므로, 이 방식의 노이즈 영향은 IMU 쪽만 확인했다.
