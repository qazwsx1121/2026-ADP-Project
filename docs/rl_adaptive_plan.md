# 강화학습 기반 Adaptive SVG-MPPI: 기존 코드 분석과 구현 계획 (1208_v2)

작성 2026-12-08. 모든 판단은 아래에 적은 소스 위치와 실험 기록(`svg_mppi_exp/results/1207_학습1/`)에 근거한다.

## 0. 확인한 문서와 규정

- 저장소에 `CLAUDE.md`와 공식 평가 문서(PDF·공지 원문)는 없다. 규정은 팀 문서에 옮겨 적힌 내용으로만 확인했다.
  - `README.md`: 평가 12/16, 팀당 30분 "직접 세팅 후 실시간 파라미터 조정 시연", "평가 중에는 파라미터를 바꾸지 않습니다"
  - `학교PC_pf검증.md`: 장애물 1/3/5 × (10바퀴 또는 3분), 첫 충돌 전 연속 랩 수 + 최고 랩 순위, 같은 비공개 seed. 구간·좌표·waypoint 번호별 파라미터는 큰 감점. 주행 중 GT 사용 감점, pose_source=pf.
  - `race_stack_changes/README.md`: F1Tenth Gym과 race_manager 수정 금지.
  - `svg_mppi_exp/tools/param_scheduler.py` 머리말(11/23): "최종 평가는 run 사이에도 설정을 바꿀 수 없어 설정 파일 하나를 학습한다".
- **규정 확인이 필요한 점** (계획의 전제와 충돌할 수 있음)
  1. "평가 중 파라미터를 바꾸지 않는다"를 사람이 바꾸지 않는다는 뜻으로 읽으면, 고정 정책이 센서로 파라미터를 바꾸는 것은 허용된다. 지금도 guide가 장애물을 피할 때 자동으로 감속하므로 같은 범주다. 다만 학습된 정책이 바꾸는 것을 교수님이 같은 것으로 보는지는 확인되지 않았다.
  2. 학습 보상의 충돌 신호는 시뮬레이터 `/sim/collision`(race_manager 채점과 같은 출처)이다. 학습에만 쓰고 평가 중에는 쓰지 않는다. Optuna 학습에서도 같은 신호를 썼다.
  3. 차량 속도는 제공 스택의 EKF가 `/car_state/odom_GT`의 속도와 IMU를 입력으로 만든 값이다(`ekf_sim.yaml`). 기존 컨트롤러도 이 값을 쓰는 제공 구조이며, 우리가 GT를 직접 구독하지는 않는다.

## 1. 기존 구조 분석 (소스 근거)

| 항목 | 현재 동작 | 근거 |
|---|---|---|
| 조향 | MPPI 최적 시퀀스의 첫 조향 `u_seq(0)` (`pp.enable: false`). PP는 시작할 때만 고르는 옵션이며 MUX는 없다. `/drive` 발행 주체는 `svg_mppi_node` 하나 | `svg_mppi_node.cpp` control_loop |
| 속도 | `/drive` 속도 = reference SDF 속도 층의 현재 위치 값 = IQP 레이스라인 vx × global_limit 0.5 × `reference_speed_scale`(현재 1.244), guide가 경로를 옮긴 곳(\|off\|>0.1 m)은 × `guide.speed_scale`(0.83). MPPI는 속도를 최적화하지 않는다(`speed_prediction_mode: reference`). 예측도 같은 속도 층을 읽으므로 명령과 예측 속도가 일치한다 | `speed_data(...)`, guide `out[i].vel` |
| 장애물 감속 | guide(라이다 장애물 → DP 회피 경로)가 경로를 옮긴 구간만 `guide.speed_scale`. 좁은 틈 전용 감속은 없다 | guide 코드 |
| 데이터 흐름 | `/scan` → 원형 부풀림 costmap(10×10 m, 0.05 m, 값 0/100) / `/car_state/odom`(pf 위치 + EKF 속도, 지연 보상) / `/global_waypoints_scaled` → ref SDF(40 Hz 별도 스레드) | node 생성자 |
| 제어 주기 | 40 Hz(25 ms). 검증 18회: calc p95 약 11 ms, 주기 초과 0~0.05% | `s5_validate.csv` |
| 시뮬레이터 | gym_bridge가 10 ms wall timer로 실시간 진행(가속 없음). `/initialpose`가 차와 PF를 함께 리셋 | `gym_bridge.py` |
| 장애물 | obstacle_spawner가 `/sim/lap_count`마다 **매 랩 새 배치**(seed 고정 시 재현 가능). 평가 10바퀴 = 배치 10개 | `obstacle_spawner.py` lap_callback |
| 기존 학습 도구 | `tune_eval.py`(Optuna, 평가 방식), `learn_grid.py`, `learn_log.py`(CSV), `run_exp.sh`(전체 스택 실행, 시작 때 ros2 프로세스 전부 pkill) | `svg_mppi_exp/tools/` |
| 기존 RL 코드 | 없음. `param_scheduler.py`는 guide 회피 중 파라미터 표를 넣는 규칙 노드(11/23 이후 미사용) | grep |
| 환경 | i7-10700K 16스레드, RTX 3080. torch 2.14.1+cpu, gymnasium 0.29.1, cloudpickle·pandas·matplotlib 있음. **stable-baselines3 없음** | import 확인 |

### 1.1 동적 파라미터 변경 가능성 (SVG-MPPI 내부)

| 파라미터 | 사용 시점 | 실시간 변경 | 근거 |
|---|---|---|---|
| `reference_speed_scale` | sdf 스레드가 매 25 ms 속도 층 생성 | **가능**(atomic, 재생성 불필요) | `ref_speed_scale_` |
| `guide.*` | 매 guide 계산 | 가능(mutex) | `on_params` |
| `local_costmap.circle_radius` (회피 여유) | 매 주기 costmap 생성 | 노드 변수만 바꾸면 가능(지금은 on_params 미지원) | `build_local_costmap` |
| `common.collision_weight` | `MPCBase`의 `const double` | **solver 재생성 필요 → warm start(이전 최적 시퀀스, guide 입자) 초기화** | `mpc_base.hpp:106`, node "solver swapped (warm start reset)" |
| `svg_mppi.steer_cov`, `lambda`, `min/max_steer_cov` | `const double` 멤버 | 재생성 필요 | `stein_variational_guided_mppi.hpp:64-84` |
| horizon, 샘플 수 | 배열 크기 | 재생성 필요(메모리 재할당) | 생성자 |

- **steer_cov는 분산이다**(`std_dev = sqrt(cov)`, `prior_samples_with_costs.cpp:53`).
- **공분산 적응이 켜져 있으면(`is_covariance_adaptation: true`, 현재 설정) `steer_cov`는 사전분포 샘플링에 쓰이지 않는다.** 매 주기 guide 입자 이력으로 가우시안을 맞춘 σ를 `[min_steer_cov, max_steer_cov]`로 잘라 예측 전 구간(H−1)의 공분산을 덮어쓴다(`stein_variational_guided_mppi.cpp` solve). `steer_cov`는 생성 시 guide 입자 초기화에만 쓰인다. 따라서 RL이 `steer_cov`를 바꿔도 효과가 거의 없고, 바꿀 때마다 warm start만 잃는다. 동적으로 의미 있는 대상은 `max_steer_cov`(탐색 폭 상한)이며, 이를 바꾸려면 공식 코드에 setter를 추가해야 한다.
- **collision_weight의 실효성이 낮다.** 충돌 비용 = costmap 값(0 또는 100) × weight이고, λ = 1에서 가중치는 exp(−cost/λ)이다. 한 스텝이라도 부딪히는 샘플은 weight 0.5에서도 exp(−50) ≈ 0이라, 0.5~3 범위에서 궤적 선택이 거의 바뀌지 않는다. 같은 효과는 costmap 값 배율(노드 쪽, 재생성 없음)로 낼 수 있으므로, 실제 효과는 ablation으로 확인한다.
- 회피 여유에 직접 작용하는 것은 `circle_radius`다(11/19: rigid→circle 0.15에서 충돌 34→11).

### 1.2 실패 분석 (현재 최고 설정)

- 5단계 검증 18회에서 충돌 6회(학습 설정 2, 기준 4)가 모두 레이스라인 s = 24~25.5 m(한 바퀴 48.8 m의 중간)에서 났다. 벽 4, 장애물 2.
- 학습 설정은 회피할 때 17% 감속해 완주는 늘었지만(7/9 대 5/9), 장애물이 없는 구간에서도 회피 중이면 느려 랩이 0.4~1.2 s 손해였다.
- 따라서 RL이 얻을 수 있는 이득은 "여유가 좁을 때만 감속하고 넓으면 감속하지 않는" 상황별 속도다. 이를 고정값으로는 표현할 수 없다.

### 1.3 학습 처리량

- 시뮬레이터가 실시간으로 진행된다. 검증 18회 기준 주행 외 오버헤드는 1회당 약 20~30 s(스택 기동, PF 초기화, 장애물 배치)다.
- 10 Hz 결정, 에피소드 3바퀴(약 40 s)라면 시간당 약 1.5~2만 transition이고, 밤새(10 h) 약 15~20만이다.
- 평가일(12/16)까지 남은 기간에 가능한 학습은 1~2회 + 비교 실험이다. **대규모 학습은 불가능하다.** 그래서 sample-efficient한 off-policy(SAC)와 저차원 관측·행동이 필수다.
- 병렬 시뮬레이션(ROS_DOMAIN_ID 분리)은 `run_exp.sh`가 시작할 때 ros2 프로세스를 모두 pkill하기 때문에 그대로는 쓸 수 없다. 새 실행기와 CPU 경합 측정이 필요하다(3단계에서 스레드 6~8개는 연산 70 ms 튐 + 충돌).

## 2. 설계

```
/scan, /car_state/odom, ref path, guide, MPPI 통계
        │ (svg_mppi_node 안, 제어 루프와 같은 데이터)
        ▼
Feature Extraction (C++) ──/mppi/rl_obs (10 Hz, seq 포함)──► RL Agent 노드 (python, numpy 추론, 가중치 고정)
                                                                  │
svg_mppi_node ◄──/mppi/rl_action (seq, 정규화 action)─────────────┘
  └ Adaptive Parameter Set (상·하한 clamp, 변화율 제한, 0.3 s 무응답·NaN → 기본 설정으로 복귀)
  └ SVG-MPPI (조향) + ref SDF 속도 (속도)  ──► /drive (발행 주체는 이 노드 하나)
```

- ROS 파라미터 set을 반복하지 않는다. 노드 안 `AdaptiveParams` 구조체를 매 제어 주기 시작 때 한 번 읽어 그 주기 전체에서 같은 값을 쓴다(mutex + seq).
- 관측은 학습과 평가 모두 같은 C++ 코드로 만든다. 정책 추론은 numpy MLP(가중치 .npz)로 해 평가 Docker에 torch가 필요 없다. 학습 때만 SB3 SAC(torch CPU)를 쓴다.
- 기존 `pp.enable`, guide, 설정 파일은 그대로 둔다. `rl.enable: false`(기본값)이면 지금과 똑같이 동작한다.

### 2.1 Observation (초기 12차원, 모두 상대량, 절대 좌표·s·waypoint 번호·seed 없음)

| # | feature | 단위 / 정규화 | 출처 |
|---|---|---|---|
| 1 | 속도 v | m/s ÷ 8 | `/car_state/odom` twist |
| 2 | yaw rate | rad/s ÷ 3 | 같음 |
| 3 | 레이스라인 횡오차 d | m ÷ 1 | pf 위치 ↔ 최근접 waypoint |
| 4 | heading 오차 | rad ÷ π | 같음 |
| 5 | 현재 곡률 \|κ\| | 1/m ÷ 2 | waypoint kappa |
| 6 | 전방 0~6 m 최대 \|κ\| | 1/m ÷ 2 | 같음 |
| 7 | 전방 장애물까지 진행 거리 | m ÷ 6.5 (없으면 1) | guide 장애물 점(정적 지도 벽 제외 라이다) |
| 8 | 회피 경로 최소 횡여유 | m ÷ 1 | guide 경로 ↔ 장애물·벽 |
| 9 | guide offset(현재) | m ÷ 1 | guide |
| 10 | MPPI 충돌 샘플 비율 | 0~1 | `solve()` collision_rate |
| 11 | 최근 1 s 조향 방향 전환 수 | 회 ÷ 20 | 조향 명령 이력 |
| 12~ | 직전 action | −1~1 | 노드가 적용한 값 |

- 갱신: 제어 루프(40 Hz)에서 계산하고 4주기마다 발행(10 Hz)한다.
- NaN, 범위 밖 값은 clamp한다. pf 위치가 한 주기에 0.5 m 넘게 튀면 플래그로 표시한다.

### 2.2 Action (기본값 = 4단계 Optuna 최고 설정 `s4_best_t38.yaml`에 대한 배율)

| 단계 | action | 범위 | 재생성 | 비고 |
|---|---|---|---|---|
| D | 속도 배율 | 0.75~1.05 × 1.244 | 없음 | 상한: 1단계에서 배율 1.3 이상은 PF 위치 튐 |
| E-1 | 회피 여유 `circle_radius` | 0.12~0.22 m | 없음 | 요청한 "조향 공분산"을 대체(1.1절 근거) |
| E-2 | 충돌 비용 배율(costmap 값) | 0.5~3 | 없음 | 요청 그대로. 효과는 ablation으로 확인 |
| 보류 | `max_steer_cov`, λ | 공식 코드 setter 필요 | — | D·E 결과를 본 뒤 결정 |
| 제외 | horizon, 샘플 수 | 메모리 재할당 | — | |

- 변화율 제한: 속도 배율 0.5/s, 여유 0.2 m/s. 1차 저역 필터 τ = 0.2 s.
- guide 감속(`guide.speed_scale`)과 곱이 중복되므로, RL을 켠 학습에서는 guide 감속을 1.0으로 두고 RL이 감속을 맡는다(이중 적용 방지).

### 2.3 Reward (0.1 s 스텝)

| 항목 | 크기 | 비고 |
|---|---|---|
| 진행 Δs | +1 / m | pf 추정 위치 기준 레이스라인 진행. [−0.5, 1.5] m로 clip(PF 튐으로 보상을 얻지 못하게) |
| 충돌 | −100, 종료 | `/sim/collision`(학습 전용) |
| 후진·정지 | Δs ≤ 0이면 진행 보상 0, 5 s 진행 없으면 −20 후 종료 | 정지 해킹 방지 |
| 조향 진동 | −0.02 × 방향 전환 수 | |
| action 변화 | −0.05 × ‖Δa‖² | |
| 주기 초과 | −0.5 × 초과 횟수 | |
| timeout | 3바퀴 또는 60 s에서 truncation(bootstrap 유지) | |

- 속도 자체가 아니라 진행 거리에 보상을 준다. 한 바퀴 48.8 m이므로 충돌 −100은 약 2바퀴 분량이다. 회피를 위한 경로 이탈 자체에는 벌점을 주지 않는다.
- 최종 모델은 보상이 아니라 검증 seed의 연속 랩, 완주율, 랩타임으로 고른다.

### 2.4 학습 환경

- Gymnasium env(`svg_mppi_exp/rl/env.py`). `step()`은 action(seq)을 발행하고, 노드가 그 seq를 적용한 뒤의 첫 관측을 기다린다. 이렇게 action과 관측 시점을 seq로 맞춘다.
- 시간: 시뮬레이터가 wall time으로 돈다. 정책 갱신(gradient step)은 에피소드 사이 리셋 시간에만 해서 주행 중 제어 타이밍에 영향을 주지 않는다(`train_freq=(1, "episode")`). torch 스레드는 2개다.
- reset(): 1차로 전체 재기동(검증된 `run_exp.sh` 경로, 약 30 s), 2차로 소프트 리셋(`/initialpose` + race_manager와 svg_mppi 노드만 재시작)을 smoke test로 비교해 고른다.
- 장애물: 학습 seed 1000~1999, 장애물 수 {0, 1, 3, 5} 혼합(1, 3, 5 위주). 매 랩 배치가 바뀌므로 커리큘럼보다 혼합 학습이 적합하다. 검증 seed 2000~2099, 최종 시험 seed 3000~(아직 안 씀).
- 체크포인트와 replay buffer는 에피소드 10개마다 저장하고, 같은 이름으로 실행하면 이어서 학습한다.

### 2.5 알고리즘 선택

- 시뮬레이터가 실시간이라 표본이 비싸다(시간당 약 2만). on-policy PPO는 표본 효율이 낮아 부적합하다.
- off-policy인 SAC와 TD3 중에서는 엔트로피 자동 조정으로 탐색이 안정적인 SAC를 쓴다. 작은 MLP 2×64를 쓴다.
- SB3 2.x(gymnasium 0.29 호환)는 `svg_mppi_exp/pylib/`에 설치한다. 개발 PC에서 pip로 받으며, 평가 때는 추론에 numpy만 쓴다.

## 3. 비교 실험 (같은 seed, 같은 시작 자세, 같은 PC)

- 비교군: A 기준(s2_best_guide), B Optuna(s4_best_t38), C 규칙 기반(전방 여유·장애물 거리로 감속하는 손 규칙), D SAC 속도만, E SAC 속도 + 여유 + 충돌 배율.
- ablation: E에서 action 하나씩 기본값으로 고정한다.
- 지표: 연속 랩, 10바퀴 완주율, 충돌(장애물·벽), 평균·최악·편차 랩, 미완주 진행률, 조향 방향 전환, calc 평균/p95/p99, 주기 초과율, pf 튐, 최소 여유 거리(진단용 GT 열은 `_gt`로 분리).
- 미완주 run의 짧은 시간은 랩타임으로 치지 않는다. 모든 run을 CSV에 남긴다.

## 4. 진행 순서와 중단 기준

1. **smoke test**(반나절): rl_obs와 rl_action 경로, `rl.enable: false`일 때 기존과 동일(3바퀴 비교), 리셋 시간과 시간당 transition 측정, 정책 무작위 action으로 제어 주기 유지 확인.
2. C(규칙 기반) 측정. 값싼 비교 기준이다.
3. D 학습(밤 1회) → 검증 seed로 B와 비교. **D가 B보다 연속 랩이 적으면 원인 분석 후 1회만 재시도하고, 그래도 안 되면 평가는 B로 간다.**
4. E 학습 → ablation → 최종 시험 seed로 A~E를 비교한다.
5. README, 규정 점검표, Docker 오프라인 실행 방법을 정리한다.


---

## 5. [12/08 갱신] 규정: 확인된 사항과 해석의 구분

| 구분 | 내용 | 출처 |
|---|---|---|
| 교수님 확인 | 위치 추정은 pf. gt 사용은 정성 평가 감점, `/map` 사용은 GT 아님 | README (11/20 답변) |
| 교수님 확인 | 구간별 하드코딩은 대폭 감점 | 11/22 공지 (학교PC_시작하기.md) |
| 교수님 확인 | Berlin 맵 자체에 대한 사전 학습·최적화는 GT 사용으로 보지 않음. 평가 중 실제 차량 위치·자세·장애물 좌표 등 GT 사용은 금지 | 사용자 전달 (12/07) |
| 교수님 확인 | F1Tenth Gym, race_manager 수정 금지 | race_stack_changes/README.md |
| 해석 (팀) | "평가 중 파라미터 변경 금지"는 사람이 주행 중·run 사이에 바꾸거나 장애물 수·배치별로 다른 설정을 쓰는 것을 금지하는 취지. 학습이 끝난 고정 정책이 센서·차량 상태로 파라미터를 정하는 것은 적응 제어 알고리즘의 일부로 허용 | 사용자 결정 (12/08), 교수님 미확인 |
| 해석 (팀) | `/sim/collision`은 학습 보상·에피소드 종료에만 사용 (평가 제어 경로에는 없음) | 사용자 결정 (12/08), 교수님 미확인 |

지키는 조건: 평가 중 가중치·정책 고정, 온라인 학습 없음, 수동 변경 없음, 모든 run 같은 정책과 규칙, 구간·배치·seed 하드코딩 없음, 평가 중 GT 없음(정책 입력은 노드가 만든 pf·라이다·정적 지도 기반 특징뿐, `/car_state/odom_GT` 미구독).

## 6. [12/08] circle_radius 확인

- 사용 위치: `build_local_costmap()`. 라이다 점마다 반지름 r 원을 costmap(10×10 m, 0.05 m)에 칠한다. 공식 MPPI는 예측 궤적의 **차 기준점 한 점**만 costmap 값과 비교한다(`mpc_base.cpp` state_cost). 따라서 r은 "점 로봇 충돌 검사에서 차 크기 + 여유"를 나타낸다.
- 시뮬레이터 충돌 판정: 차 중심 기준 0.58 × 0.2032 m 직사각형(`collision_models.get_vertices`, `sim_params.yaml`). 반폭은 0.10 m다. 현재 r = 0.15 m = 반폭 0.10 + 여유 0.05이며, 길이 방향(±0.29 m)은 덮지 못하는 근사다. 공식 rigid 방식은 현재 자세의 직사각형을 쓰지만 헤어핀에서 막혀 11/19에 원형으로 바꿨다.
- 결정: RL 범위는 **0.15~0.25 m (하한 = 검증된 설정값)**. 노드가 `rl.radius_min`을 `local_costmap.circle_radius`보다 작게 두지 못하게 막는다. 즉 정책은 여유를 늘릴 수만 있고 물리 충돌 영역을 줄이지 못한다.
- 일관성: costmap은 매 제어 주기 새 스캔으로 다시 만들고, 반경은 그 주기 시작 때 한 번 정해 같은 주기의 solve에 쓴다. guide DP 여유(`obs_clear_d` 0.45 m)는 별도이며 바뀌지 않는다.
- 예상 영향: 반경을 키우면 회피를 일찍·크게 하지만 좁은 틈에서 막힐 수 있다(11/19 고정값 0.20~0.30은 헤어핀에서 막힘). 상황별로 키우는 것이 고정값보다 나은지는 E 단계 ablation으로 확인한다.
- 충돌 비용 배율은 costmap 값 배율로 구현한다(지도 안에서 collision_weight와 같음, solver 재생성 없음). 지도 밖 기본값 100은 공식 코드 그대로다.

## 7. [12/08] 학습 처리량: 측정 결과

| 항목 | 결과 | 근거 |
|---|---|---|
| 시뮬레이션 가속 | 불가. gym_bridge가 10 ms **wall** timer로 한 스텝씩 진행하고 `/clock`을 내지 않는다(scorer 주석도 같음). sim time으로 돌리려면 모든 노드의 시간 기준과 연산 지연의 물리적 의미가 바뀐다 | `gym_bridge.py` drive_timer, `scorer.py` now() |
| 에피소드 리셋 (재기동 없음) | **0.5~0.6 s**. `/initialpose`(gym 차량 상태 + PF 재초기화, 공식 인터페이스) + `/mppi/rl_reset`(정지, solver 새로 생성 49~94 ms, 조향·guide·장애물 기억 초기화). 재기동은 학습 실행기 10 s, run_exp.sh 20~30 s | smoke1/smoke.txt |
| Headless | gym_bridge_launch.py가 RViz를 항상 띄운다(수정 금지 파일). 학습 실행기는 자기 프로세스 그룹의 rviz2만 PID로 끈다 | sim_instance.py |
| run_exp.sh 종료 방식 | 시작할 때와 끝날 때 `pkill -f`로 PC 전체의 ros2 launch·gym_bridge·svg_mppi_node 등을 끈다. 그래서 동시 실행이 불가능하다. 평가 도구라 그대로 두고, 학습 실행기는 ROS_DOMAIN_ID를 나누고 자기 프로세스 그룹만 끈다 | run_exp.sh, sim_instance.py |
| CPU 병목 | 인스턴스 1개 = 코어 5.7개, 그중 svg_mppi_node 3.75개는 OpenMP 스레드 spin 대기. `OMP_WAIT_POLICY=PASSIVE`(학습 전용, 같은 알고리즘·스레드 수)로 1.8개가 되며, 연산 시간은 평균 9.48→9.53 ms, p95 11.1→11.5 ms로 거의 같다 | bench.csv |
| 병렬 1/2/4 (PASSIVE, 측정 노드 포함) | 1개: p95 11.6 ms, 주기 초과 0%. 2개: p95 13~14 ms, 0.07%, 실시간 1.0. 4개: 평균 30~41 ms, 주기 초과 57~97% (물리 코어 8개 부족). 4개 + 코어 고정: 99%. spin 대기 2개: 1~2% | bench.csv |
| 실제 학습 루프 1/2/3 actor | 시간당 3.2만 / **6.6만** / 9.7만 transition. 주기 초과(제어 주기 기준) 0% / 0.02% / 0.4~0.5%, 연산 최대 18 / 42 / 89 ms → **actor 2개 채택**. 3개는 데이터 +48%지만 평가와 다른 지연이 생김 | rl_runs/thr_N*/episodes.csv |
| SAC 학습 연산 | 2×64 MLP, batch 256, torch CPU 1 스레드: gradient step 9~12 ms (초당 약 100회). actor 2개는 초당 약 18 transition이므로 UTD 1에서 learner는 코어 0.2개 수준. 병목은 시뮬레이션 쪽 | train_sac.py --bench-learner |
| Docker 병렬 | 이 PC는 컨테이너 안이고 컨테이너를 더 띄우지 않았다. 같은 효과는 ROS_DOMAIN_ID 분리로 얻었고, 한계는 CPU다 | — |

결론: 처음 추산한 시간당 2만에서 시간당 **6.6만**(3.3배)으로 늘렸다. 실시간 진행과 물리 코어 수가 남은 한계다.

## 8. [12/08] D1 학습(속도 배율 1차원)과 검증

- 학습: actor 2개, 3시간, 19.7만 transition(약 1,700바퀴), 장애물 수 {0,1,3,5} 섞음, seed 10000~ (검증·시험 seed와 겹치지 않음). 학습 중 주행은 확률적 정책이라 충돌률이 에피소드당 약 20%에서 줄지 않았다(곡선: `svg_mppi_exp/rl_runs/D1/curves.png`).
- 학습된 결정적 정책: 전방에 장애물이 없으면 속도 배율 0.96, 장애물이 가까우면 0.82, 장애물이 가깝고 횡여유가 좁으면 0.77. 학습 중 충돌 238건 중 대부분이 s 16~26 m 한 구간이었다.
- 검증(평가 조건 `run_exp.sh eval=1`, seed 2001~2003 x 장애물 1/3/5, 10바퀴, `results/1208_v2/val_D1/`):

| 설정 | 완주 | 평균 연속 랩 | 완주 랩 평균 | 최고 랩 | 조향 전환/100 |
|---|---|---|---|---|---|
| B Optuna (`s4_best_t38`) | 3/9 | 6.44 | 13.88 | 12.81 | 43.7 |
| C 규칙 기반 속도 | 4/9 | 5.89 | 13.10 | 12.50 | 43.8 |
| D SAC 속도 (D1) | 4/9 | 7.11 | 14.47 | 13.24 | 43.0 |

- D는 B보다 연속 랩이 약간 많지만(9회라 차이는 run 1~2개 수준) 랩이 0.6 s 느리다. 중단 기준(D가 B보다 연속 랩이 적으면 재시도)에는 걸리지 않았다.

## 9. [12/08] 헤어핀 꼭짓점 장애물 충돌: 원인과 guide 곡률 제약

- 검증 충돌 16건 중 11건이 같은 곳이었다(s ≈ 24.3, 왼쪽 헤어핀 곡률 1.05 1/m, 장애물이 꼭짓점 s 24.6에 놓인 경우). B·C·D가 같은 seed, 같은 랩에서 똑같이 바깥 벽에 닿았다.
- 고정값 시험(`results/1208_v2/apex_probe.csv`): 속도 0.5배, 반경 0.25 m, 충돌 비용 0.5배·3배 모두 같은 곳에서 충돌했다. 속도 0.7배만 한 번 통과했다. 그래서 RL action(속도·반경·충돌 비용)으로는 해결되지 않는 실패로 판단했다.
- 진단(`analysis/apex_frames.py`, bag의 costmap·MPPI 최적 경로·기준 경로): guide가 장애물을 피하려고 레이스라인을 바깥(-0.85 m)으로 옮겼다. 그런데 옮기는 폭이 커브 안에서 급히 바뀌거나, 다음 반대 방향 커브의 안쪽에 그대로 남으면서 기준 경로 곡률이 3~5 1/m가 됐다(차 한계 1.35: 축간 0.330 m, 최대 조향 0.419 rad). MPPI는 이 꺾임을 따라가지 못하고 충돌 샘플이 80~100%가 되어 직진했고, 결국 바깥 벽에 닿았다.
- 수정(우리 노드 코드, 공식 solver·gym·race_manager 수정 없음): `guide.max_ref_kappa`. guide DP에 기울기 상태를 더해 실제로 옮긴 점 3개의 곡률(Menger)을 계산하고, 상한을 넘으면 `w_kappa`(1/m당)만큼 비용을 준다. 트랙 좌표·구간 번호를 쓰지 않는 일반 규칙이다. 기본값 0이면 기존 1차 DP를 그대로 쓴다. 계산은 평균 1.3 ms, 최대 3.8 ms다(기존 0.2/0.7 ms, 40 Hz).
- 상한 1.2에서는 기준 경로가 부드러워졌지만 차 한계에 너무 가까워 여전히 충돌했다. 상한 0.8과 `w_kappa` 1e4에서는 같은 seed 두 개 모두 꼭짓점 장애물을 여러 번 통과했다.
- 18회 검증(`results/1208_v2/val_kappa.csv`, seed 2001~2003과 501~503 x 장애물 1/3/5):

| 설정 | 충돌한 run | 벽 충돌 | 완주 랩 평균 | 평균 연속 랩 (채점) |
|---|---|---|---|---|
| B | 8/18 | 6 | 13.87 | 7.78 |
| B + max_ref_kappa 0.8 | 5/18 | 3 | 14.00 | 7.89 |

- 남은 충돌 5건 중 3건은 헤어핀 부근에 장애물이 2개 이상 놓인 경우, 2건은 s ≈ 18의 밀집 장애물과의 충돌이다.
- 채점기 현상: 곡률 상한 run 3개가 충돌 없이 시간이 끝났다. 채점기가 GT 위치의 1.5 m 이상 점프를 사람이 차를 옮긴 것으로 보고 랩을 무효로 했기 때문이다(`car was moved to (5.7, -14.3)`). 주행 기록에는 점프가 없다. 모두 랩 통과 0.6~3.3 s 뒤 같은 구간에서 났고, 이전 Optuna run 2개에서도 있었다(약 300 run 중 5회). 시뮬레이터와 장애물 코드는 차 위치를 바꾸지 않는다. 원인은 확인하지 못했고 수정 금지 코드 쪽이라 기록만 한다.
- 이후 RL 학습은 이 수정을 넣은 `configs/rl/rl_base_k.yaml` 위에서 한다(E2부터).

## 10. [12/08] E2 학습(속도 배율 + 회피 반경, 2차원)

- 학습: `rl_base_k.yaml` 위, actor 2개, 3시간, 19.6만 transition, seed 20000~ (D1과 같은 장애물 수 섞기). 두 actor 모두 끝까지 살아 있었다(시간당 5~7.6만 transition).
- 학습 정책은 회피 반경을 평균 0.205 m로 썼다(기본 0.15, 범위 0.15~0.25). 속도 배율은 평균 0.95 안팎이다.
- 학습 중 충돌률(확률적 정책, 앞/뒤 절반): 장애물 1개 0.06 → 0.02, 3개 0.33 → 0.21, 5개 0.38 → 0.34. D1은 옛 기준(곡률 제약 없음) 위에서 뒤 절반이 0.12 / 0.28 / 0.53이었다. 기준 설정이 달라서 정책만의 효과로 보지 않는다. 비교는 시험 seed의 결정적 정책 주행(아래 최종 비교)으로 한다.
- E2 끝난 뒤 E3(속도 + 반경 + 충돌 비용 배율, 3차원, 8시간), 시험 seed 3001~3003 x 장애물 1/3/5 x 10바퀴 최종 비교(A, B, Bk, C, D, E2, E3), E3 차원별 고정 ablation을 밤 배치(`svg_mppi_exp/rl/night_batch.sh`)로 돌린다. ablation의 고정 값은 설정 파일 기본값이다(`rl_agent_node.py`의 `fix`, 정책 출력의 해당 차원만 덮어씀).

## 11. [12/09] E3 학습(속도 + 반경 + 충돌 비용 배율, 3차원)

- 학습: `rl_base_k.yaml` 위, actor 2개, 8시간, 51.5만 transition, seed 30000~. 두 actor 모두 끝까지 살아 있었다.
- 정책이 쓴 값(에피소드 평균): 속도 배율 약 1.0(E2는 0.95), 회피 반경 0.20 m, 충돌 비용 배율 1.8 → 2.1. 반경과 충돌 비용으로 여유를 늘린 만큼 속도를 올리는 쪽으로 배웠다.
- 학습 중 충돌률(확률적 정책, 앞·중간·뒤 1/3): 장애물 1개 0.04 / 0.05 / 0.02, 3개 0.29 / 0.21 / 0.26, 5개 0.34 / 0.39 / 0.37. 8시간 동안 뚜렷이 줄지 않았다. 학습이 늘린 것은 충돌을 줄이는 쪽보다 속도 쪽이다.
- 평가에 쓰는 정책 파일: `results/1208_v2/policies/E2_final.npz`, `E3_final.npz` (마지막 actor 가중치, sha256은 같은 폴더 `SHA256SUMS`).

## 12. [12/09] 채점기 teleport 무효: 차는 움직이지 않았다

- 최종 비교 첫 9 run 중 5 run에서 채점기가 `car was moved to (...) — this lap is void`를 냈다(A, Bk, D. 어제 오후 검증은 65 run 중 3 run). 평가 run(`eval=1`)은 복구·초기화를 하지 않으므로 사람이 차를 옮긴 일이 없다.
- 같은 `/car_state/odom_GT`를 같은 깊이(10)로 받는 우리 기록(`exp_monitor.py`, 40 Hz)에는 점프가 없다: 샘플 간 최대 이동 0.25 m, 채점기가 말한 "옮겨진 위치"는 실제 주행 궤적 위(오차 2 cm 이내)에 있다. 그때 속도(4.0 / 2.3 m/s)로 보면 채점기가 0.4~0.65 s 동안 GT를 받지 못한 뒤 다음 메시지를 받아 1.5 m 넘는 이동으로 본 것이다.
- 채점기(`race_manager/scorer.py`, 수정 금지)는 콜백마다 거리 1.5 m만 본다. 원인(채점기 프로세스 정지인지 DDS 전달 누락인지)은 아직 모른다. 이 PC의 `/dev/shm`에 끝난 프로세스의 FastDDS 공유 메모리 조각이 682개 남아 있다(살아 있는 프로세스가 쓰는 것은 30개). 배치가 끝난 뒤 별도 수신 노드로 GT 도착 간격을 채점기와 함께 기록해 확인한다.
- 우리 `summarize.py`는 partial 랩에서 연속 랩을 끊는다. 공식 규정은 "첫 충돌 전 연속 랩"이고 채점기도 partial 랩을 랩 수에 넣는다. 그래서 비교 보고서(`compare_report.py`)에 `streak_nv`(충돌 랩에서만 끊음)와 teleport 수를 함께 낸다. 그림의 연속 랩은 `streak_nv`다.
- 공식 평가에서도 같은 일이 나면 랩 하나가 최고 랩 후보에서 빠진다. 평가 전에 새 컨테이너(빈 `/dev/shm`)에서 시작하는 것을 팀 점검 항목에 넣는다.
