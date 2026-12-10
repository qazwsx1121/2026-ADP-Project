# biased_mppi — Biased-MPPI 컨트롤러 (8조 후보 1, 12/10~)

Trevisan & Alonso-Mora, "Biased-MPPI: Informing Sampling-Based Model Predictive Control by Fusing Ancillary Controllers"
(IEEE RA-L 2024)의 공식 구현 [tud-amr/mppi_torch](https://github.com/tud-amr/mppi_torch) (예제: [tud-amr/biased-mppi](https://github.com/tud-amr/biased-mppi))의
`mppi_mode: simple` + `sample_other_priors: True`를 C++로 옮긴 ROS 2 노드입니다. **조향과 속도를 모두** 이 노드가 정합니다.
플래너는 따로 없고, 레이스라인(`/global_waypoints_scaled`)을 기준으로 씁니다.

```
/scan  /car_state/odom (pf)  /global_waypoints_scaled   →  biased_mppi_node  →  /drive (조향 + 속도)
```

## 실행
```bash
cd ~/forza_ws/race_stack && colcon build --packages-select biased_mppi && source install/setup.bash
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf   # T1 (pf 필수, gt는 감점). RViz 2D Pose Estimate 로 시작 위치 지정
ros2 launch biased_mppi biased_mppi_launch.xml                                      # T2 (설정: config/biased_mppi.yaml, 다른 파일은 params:=<yaml>)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=3   # T3
```
- 설정 값은 시작할 때만 읽습니다. 평가 중에는 바꾸지 않습니다.
- 실험 스크립트 (평가 방식, 시작 위치 초기화까지 자동): `PF_STAMP_SCAN=2 bash svg_mppi_exp/tools/run_exp.sh <tag> obs=3 seed=2026 eval=1 maxlaps=10 pose=pf`
- 기본 설정 = 실험 **B20s185** (B19 + 기준 속도 배율 1.85). 실험 설정 파일: `svg_mppi_exp/configs/exp1210/`, 결과와 실패 원인: [`svg_mppi_exp/results/1210_biased/README.md`](svg_mppi_exp/results/1210_biased/README.md)

## 알고리즘
매 주기 (40 Hz, `control_sampling_time` 0.025 s):
1. 위치 지연 보정: pf 위치의 나이만큼 현재 속도·회전 속도로 앞으로 예측 (`pose_latency_comp`, 최대 0.4 s). 이후 계산은 모두 이 위치 기준 차 좌표계
2. 라이다 점으로 차 주변 거리장(EDT, 0.05 m 격자, 차 기준 앞 11 m · 뒤 3 m · 양옆 6 m)을 만듦
3. 이전 해 U (T×2: [조향, 속도])를 한 칸 앞으로 민다 (마지막 칸 반복)
4. K = 1000개 샘플 = U + 가우시안 잡음 (분산 조향 0.04, 속도 1.0), 입력 한계로 자름. 한 샘플은 null action(조향 0, 속도 0 = 직진 제동), 한 샘플은 U 그대로
5. **앞쪽 12개 샘플은 보조 제어기(prior)가 덮어씀** — 각 예측 단계에서 그 샘플 자신의 예측 상태로 제어기를 돌림(폐루프). 이것이 Biased-MPPI의 핵심
6. 모든 샘플을 예측 (T = 30단계, 단계 간격 dt = clamp(4 m / (30 · max(v, 0.5)), 0.03, 0.15) → 항상 약 4 m 앞까지) → 비용 c_k
7. 가중치 w_k = exp(−(c_k − min c)/λ)/η,  U ← U + Σ w_k (u_k − U)
8. λ 자동 조정: 유효 샘플 수 > 50 → λ×0.9, < 10 → λ×1.2, 최대 50
9. Savitzky-Golay 필터(창 9, 2차)를 거친 첫 입력을 `/drive`로

### 예측 모델 (f1tenth_gym 에 맞춤)
| 항목 | 값 |
|---|---|
| 조향 | 명령을 3.2 rad/s 로 따라감, 최대 0.4189 rad |
| 속도 | a = clamp(4.755 (v_cmd − v), ±9.51), 최고 10 m/s, 후진 최대 0.4 m/s (`min_speed` −0.4) |
| 경로 | 기구학 자전거 모델 (휠베이스 0.3302), 곡률 ≤ 8 / v² (횡가속 8 m/s², `max_lat_accel`) |
| 차체 | 원 3개 (차 중심 기준 −0.19, 0, +0.19 m, 반지름 0.17) |

### 비용 (예측 단계마다 더함)
| 항목 | 값 |
|---|---|
| 충돌 | 라이다 점과 겹치면 1e4 + 1e5 × 겹친 깊이. 한 번 부딪히면 그 뒤 단계도 모두 충돌로 치고(`collision_latch`), 예측 차는 그 자리에 멈춤(`collision_freeze`) |
| 여유 | 차체에서 0.30 m 안쪽이면 300 × (부족분)² |
| 레이스라인 | 옆 거리 2 × d², 방향 오차 1 × e², 속도 1 × (v cos(방향 오차) − 기준 속도)² |
| 조향 변화율 | 0.05 × (Δ조향 / dt)² |
| 진행 부족 (예측 끝) | 100 × max(0, 기준 속도로 갔을 거리 − 레이스라인 따라 실제 간 거리) [m당] |

- 기준 속도 = `/global_waypoints_scaled` 속도 × 1.85 (`cost.reference_speed_scale`)
- 정지거리 속도 상한: 모든 샘플의 속도 명령 ≤ √(2 × 5 × (조향 원호 위 빈 거리 − 0.3)), 단 3 m/s 아래로는 내리지 않음 (`mppi.brake_*`)

### 보조 제어기 (prior) 12개
| 종류 | 개수 | 내용 |
|---|---|---|
| Pure Pursuit | 6 | 레이스라인을 옆으로 0, +0.4, −0.4, +0.2, −0.2 m 옮긴 선을 따라감 (기준 속도), 레이스라인 그대로 기준 속도 절반 1개 |
| Follow-the-Gap | 2 | 거리장에서 가장 빈 방향(레이스라인 쪽 가중)을 따라감, 기준 속도 1.0 / 0.6배 |
| 3점 회전 | 4 | 0.6 s 또는 1.2 s 동안 왼쪽·오른쪽 끝까지 꺾고 후진(−0.4 m/s), 그 뒤 레이스라인 Pure Pursuit (기준 속도 0.6배) |

## 결과 (기본 설정 B20s185, pf, 평가 방식)
| 조건 | 결과 |
|---|---|
| 장애물 5개, 10랩, seed 9개 | 8/9 완주, 충돌 0 (seed 306 헤어핀 장애물 사이에서 멈춤), 랩 중앙값 10.87 s |
| 장애물 1개 / 3개, 10랩, seed 2026·11 | 모두 완주, 랩 중앙값 10.3~10.5 s / 10.7~10.8 s |
| 장애물 5개, 최대 100랩, seed 9개 | 7개 100랩 무충돌, seed 5 14랩째 벽 충돌, seed 306 10랩째 멈춤 |

남은 문제: 긴 직선 끝 코너(s40~45)에서 늦은 감속, 헤어핀 안 2~3 m 간격 장애물 사이 멈춤. 자세한 내용은 결과 기록 참고.

## 확인용 토픽
`/mppi/best_path`, `/mppi/candidate_paths` (`visualize_priors: true` 일 때 prior 예측 궤적, 초록 = 충돌 없음, 빨강 = 충돌),
`/mppi/local_costmap` (`publish_costmap_every`), `/mppi/calculation_time` [ms], `/mppi/collision_rate` (충돌한 샘플 비율), `/mppi/cost`, `/mppi/speed`,
`/mppi/prior_weight` (prior 샘플이 받은 가중치 합), `/mppi/lambda`
