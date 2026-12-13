# race_stack_changes — 수업 race stack(misys:forza_full) 에서 우리가 고친 파일

이 폴더의 파일은 `~/forza_ws/race_stack/` 아래 같은 경로에 그대로 덮어쓴다. `apply_to_pc.sh` 가 자동으로 복사하고 해당 패키지를 다시 빌드한다.
F1Tenth Gym 시뮬레이터와 race_manager 는 수정하지 않는다 (최종 평가 규칙).

| 파일 | 패키지 | 바꾼 내용 |
|---|---|---|
| `particle_filter/particle_filter/particle_filter.py` | particle_filter (위치 추정) | 오도메트리 이동량 계산 방식 (아래) |
| (같은 파일) | particle_filter | 위치 메시지 시각 옵션 `pose_stamp` (12/09 국소이, 아래). 최종은 기본값 `publish` (원본 동작) |
| `stack_master/launch/berlin_sim_launch.xml` (새 파일) | stack_master | GT 없는 시작: base_system(pose_source pf, `use_ekf:=false`) + `berlin_model_odom` + `berlin_start` (서병수, 아래) |
| `stack_master/stack_master/berlin_model_odom.py` (새 파일) | stack_master | EKF 대신 `/early_fusion/odom`: 주행 명령 + 시뮬 속도 제어기 모델 + IMU (서병수). 출발 순간 처리 (국소이) |
| `stack_master/stack_master/berlin_start.py` (새 파일) | stack_master | 시뮬레이터·파티클 필터를 `sim.yaml` 공식 출발 자세로 맞춤 (서병수) |
| `stack_master/setup.py`, `stack_master/package.xml` | stack_master | 위 두 노드 등록, 의존성 |
| `stack_master/launch/base_system_launch.xml` | stack_master | 인자 `use_ekf`(기본 true), `ekf_odom_topic` 을 아래 launch 로 넘김 |
| `utilities/nodes/frenet_odom_republisher/launch/frenet_odom_republisher_launch.xml` | frenet_odom_republisher | `use_ekf:=false` 면 EKF 를 띄우지 않음 |
| `state_estimation/launch/ekf_launch.py` | state_estimation | 인자 `ekf_odom_topic`(기본 `/car_state/odom_GT`, 원래 동작) |

원본 대비 변경 내역: `particle_filter.diff` (컨테이너 race_stack 의 `git diff` 결과)

## particle_filter: 오도메트리 이동량 계산 (11/24, v4)

### 문제
`pose_source:=pf` 로 달리면 1바퀴 안에 벽에 부딪혔다. 기록을 보면 충돌 직전마다 파티클 필터 위치가 1.5~11 m 순간이동했고,
그 직전에 EKF 오도메트리(`/early_fusion/odom`)가 먼저 6~16 m 튀었다.
원래 `odomCB` 는 연속된 두 EKF **위치**의 차이를 모든 파티클의 이동량으로 써서, EKF 가 튀면 필터 전체가 같이 순간이동했다.

### 원인
- 시뮬레이터(gym_bridge)와 모든 노드는 시스템 시계로 메시지 시각(stamp)을 찍는다 (`use_sim_time` 없음).
- 개인 PC(Windows + WSL2)에서는 **아무것도 안 돌릴 때도 시스템 시계가 약 32초마다 2.94초씩 앞으로 점프했다**
  (같은 순간 monotonic 시계는 10 ms 만 흐름 — 컨테이너 밖 WSL 에서 측정). 시뮬 속 차는 그대로인데 메시지 시각만 2.94초 건너뛴다.
- EKF 는 다음 측정까지의 시각 차이(2.94 s)만큼 마지막 속도로 위치를 외삽해서 한 번에 6.4 m, 8.2 m, 13 m 씩 튀었다.
  방향도 각속도 x 2.94 s 만큼 튀었다가 다음 메시지에서 돌아온다.
- 이와 별개로 CPU 가 바쁘면 EKF 자체가 ~0.35 s 씩 멈춘다 ("Failed to meet update rate"). 이때는 시뮬 속 차가 실제로 움직였다.
  `/car_state/odom` 은 EKF 메시지가 올 때만 나오므로 pf 든 gt 든 컨트롤러가 받는 위치도 같이 멈춘다.
- 학교 PC(우분투 직접 설치)에서는 같은 측정으로 시계 점프가 있는지 확인이 필요하다. 없더라도 아래 수정은 해가 없다.

### 고친 것 (`odom_motion: velocity`, 기본값)
1. 이동 거리는 EKF 위치 차이 대신 **EKF 속도 x 메시지 간격**으로 계산한다 (호(arc) 모양, 방향 변화 = EKF 방향 변화).
   EKF 방향 변화가 각속도 x 간격과 0.3 rad 이상 다르면 각속도 x 간격을 쓴다.
2. **시계 점프 감지**: 메시지 시각 차이가 실제로 메시지를 받은 간격(monotonic 시계)보다 `odom_clock_jump`(1.0 s) 넘게 크면
   시계가 점프한 것으로 보고 받은 간격을 쓴다. 경고 로그 `system clock jump #N`.
   (0.25 s 로 했더니 EKF 의 진짜 0.36 s 멈춤을 시계 점프로 잘못 판단한 적이 있어 1.0 s 로 올림. WSL 점프는 2.9 s)
3. **진짜 공백**: 그래도 간격이 `odom_gap_dt`(0.5 s, 평소 0.02 s) 보다 길면 그 사이 시뮬 시간이 얼마나 흘렀는지 알 수 없다고 보고,
   파티클마다 0 ~ 간격(최대 `odom_gate_max_dt` 0.5 s) 사이의 시간을 따로 뽑아 그만큼 움직인다. 어느 쪽이 맞는지는 라이다 측정이 고른다.
   경고 로그 `odometry gap #N`.
4. 2, 3 의 메시지와 그 다음 메시지는 EKF 방향이 튀었다 돌아오는 중이라 방향 변화를 각속도 x 간격으로 쓴다.
5. 원래 방식(위치 차이)은 `odom_motion: pose` 로 쓸 수 있고, 이때는 위치 차이를 속도로 확인하는 점프 차단(`odom_gate`)이 적용된다.

파라미터: `odom_motion` (velocity | pose), `odom_clock_jump`, `odom_gap_dt` (0 = 끔), `odom_gate_max_dt`, `odom_gate`, `odom_gate_trans`, `odom_gate_rot`.
`svg_mppi_node` 쪽에도 같은 원인 대응이 있다: 위치 지연 보정(`pose_latency_comp`)이 위치의 나이를
(도착할 때의 지연 + 도착 후 흐른 시간, steady 시계)로 재서 시계 점프에 속지 않고, EKF 멈춤(~0.35 s)은 `pose_latency_max`(0.4 s)까지 예측한다.
실험 도구 `init_pf_pose.py` 는 시작 위치를 보낸 뒤 particle filter 추정이 1 m 안으로 들어왔는지 확인하고 아니면 다시 보낸다
(한 번은 초기 위치 메시지가 사라져 particle filter 가 14 m 떨어진 곳에서 시작했다).

### 결과 (11/24, 개인 PC, pose=pf, 장애물 3개, 평가 방식: 첫 충돌 / 10바퀴 / 3분, 설정 G + 곡률 0.65)
위치 오차 = particle filter 추정 vs 시뮬 실제 위치 (실험 기록용으로만 비교, 주행에는 안 씀).

| 버전 | seed 7 | 11 | 2026 | 42 | 5 |
|---|---|---|---|---|---|
| 수정 전 (원본) | 모든 run 이 1바퀴 안에 충돌, 위치가 1.5~11 m 순간이동 | | | | |
| v5 (시계 점프 감지) | 8바퀴, 0.18 m | 9바퀴 무충돌, 0.18 m | 3바퀴, 0.17 m | 0, 0.17 m | 4바퀴, 0.17 m |
| v6 (현재) | 9바퀴 무충돌, 0.18 m | 0 (A), 0.13 m | 0 (B), 1.74 m | — | 1바퀴, 0.16 m |

- v5/v6 의 충돌 9번 중 7번은 위치 오차 0.1~0.2 m 상태에서 났다 (위치 추정 문제 아님). 같은 seed 를 gt 위치로 돌려도 같은 곳에서 충돌했다 (2026: S자 헤어핀 벽, 42: 헤어핀 입구 장애물).
  대부분 장애물을 피하던 guide 가 곡률 규칙(0.65)으로 헤어핀 입구에서 꺼지거나, 헤어핀 직후 장애물을 늦게 피한 경우 → 컨트롤러 쪽 과제.
- (A) race_manager 의 장애물 생성이 출발 후 ~2.3 s 늦게 끝나서 첫 바퀴 장애물이 차 바로 위에 생김 (생성 0.04 s 뒤 충돌, 피할 수 없음).
  지금까지 run 중 13번 발생. race_manager 는 수정 금지라 기록만 함.
- (B) 헤어핀 입구에서 MPPI 계산이 50~120 ms (주기 25 ms) 로 늘며 CPU 가 부족해 particle filter 갱신이 밀렸고, 방향이 0.25 rad 뒤처진 뒤 위치를 잃었다.
  남은 위치 추정 위험은 CPU 부족 (다음 과제: particle filter 계산량 / 우선순위).

## particle_filter: 위치 메시지 시각 `pose_stamp` (12/09 국소이, 실험 C6b)
- `pose_stamp: publish` (기본, 원본 동작): 내보내는 위치의 stamp = 내보내는 시각
- `pose_stamp: update_start`: stamp = `update()` 를 시작한 시각. 계산 시간(~30 ms)만큼 위치가 더 오래된 것으로 표시된다. 환경변수 `PF_STAMP_SCAN=2` 로 켠다
- SVG-MPPI 때 위치 나이를 작게 잡아 벽을 장애물로 잘못 보던 문제 대응으로 만들었다 (가짜 장애물 31% → 5~10%).
  Biased-MPPI 실험(B0~B56)은 `PF_STAMP_SCAN=2` 로 돌렸다.

### 최종 선택: 기본값 `publish` (12/12 지민혁 측정)
Biased-MPPI B46, 장애물 1/3/5 × seed 7개(8 31 64 256 512 777 1234) × 1회, IMU/odom 노이즈 켬, 평가 방식(첫 충돌 / 10랩 / 180 s), 학교 PC.

| 설정 | 10랩 무충돌 장애물 1 / 3 / 5 | 최고 랩 평균 [s] 1 / 3 / 5 |
|---|---|---|
| `publish` (기본) | 7/7, 7/7, 7/7 | 9.82, 10.04, 10.21 |
| `update_start` (`PF_STAMP_SCAN=2`) | 7/7, 6/7, 6/7 | 9.77, 10.01, 10.15 |

- `update_start` 의 실패 2번은 모두 seed 31 의 7번째 랩, 같은 곳(s 43.1 m, 장애물 충돌)이다. seed 31 (장애물 3·5) 만 모으면 `update_start` 4번 중 4번 실패,
  `publish` 12번 중 3번 실패 (후진 끈 B46 과 반복 포함). 자세한 결과: `exp_tools/results/1212_final/README.md`
- 최고 랩은 `update_start` 가 0.03~0.06 s 빠르지만, 순위에는 랩 수(무충돌 연속 랩)가 더 커서 `publish` 를 골랐다.
  코드 기본값이 이미 `publish` 이고 데모 실행(`final_demo/run_demo.sh`)은 환경변수를 쓰지 않으므로 바꿀 것은 없다.

## GT 없는 오도메트리와 출발 (12/13 서병수, 출발 순간 처리 국소이)

최종 평가는 주행 중 GT 사용을 금지한다. 수업 기본 EKF(`ekf_sim.yaml`, 고치지 않음)는 `/car_state/odom_GT` 의 속도(vx, vy)를 입력으로 쓰고, EKF 출력
`/early_fusion/odom` 은 파티클 필터 이동량과 `/car_state/odom` 속도(주행 노드 입력)로 들어간다.
`berlin_sim_launch.xml` 은 EKF 를 띄우지 않고(`use_ekf:=false`) `berlin_model_odom` 이 같은 토픽을 내며, `berlin_start` 가 출발 위치를 `sim.yaml` 공식 출발 자세로 맞춘다.
- 원리와 서병수 시험 결과: `exp_tools/results/1213_biased_byeongdsu/gtfree_odom/README.md` (브랜치 `1213_biased_gtfree_odom`), 원본 diff `archive/mpcc/berlin_mpcc/race_stack/race_stack.diff`.
- 출발 순간 처리 (국소이, 브랜치 `1212_biasedmppi_B59_pr` 의 `exp_tools/results/1211_biased/README.md` 12/13 절): 시뮬레이터가 첫 명령을 0~1.05 s 늦게 받는 동안 모델이 속도를 올리면 파티클 필터가 앞으로 튀어 0랩이 됐다.
  IMU 가속도로 출발을 확인한 뒤에만 속도를 올리고, 명령이 늦게 오면 IMU 가속도로 계산하고(첫 스텝의 튀는 값은 ±1.2 a_max 로 자름).
- `base_system_launch.xml` 의 `use_ekf` 기본값은 true 라서 원래 실행 방법의 동작은 그대로다. 비교 실험: `run_exp.sh odom=ekf`.
