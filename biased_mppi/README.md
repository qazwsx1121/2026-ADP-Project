# biased_mppi — Biased-MPPI 컨트롤러 (8조, 12/10~)

Trevisan & Alonso-Mora, "Biased-MPPI: Informing Sampling-Based Model Predictive Control by Fusing Ancillary Controllers"
(IEEE RA-L 2024)의 공식 구현 [tud-amr/mppi_torch](https://github.com/tud-amr/mppi_torch) (예제: [tud-amr/biased-mppi](https://github.com/tud-amr/biased-mppi))를
C++로 옮긴 ROS 2 노드입니다. 12/10부터 SVG-MPPI(svg_mppi 패키지)를 대신합니다. **조향과 속도를 모두** Biased-MPPI가 정합니다.

```
/scan  /car_state/odom  /global_waypoints_scaled   →  biased_mppi_node  →  /drive
```

## 실행
```bash
cd ~/forza_ws/race_stack && colcon build --packages-select biased_mppi && source install/setup.bash
ros2 launch stack_master berlin_sim_launch.xml                                     # T1 (최종 스택: pf + GT 없는 오도메트리 berlin_model_odom, EKF 끔, berlin_start 가 공식 출발 자세로 PF 초기화. race_stack_changes/ 설치 필요)
ros2 launch biased_mppi biased_mppi_launch.xml                                      # T2 (설정: config/biased_mppi.yaml)
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=3   # T3
```
기본 설정 (12/13~): T17 = B59 + brake_decel 8.0, collision_radius 0.16, min_speed 0.0(후진 끔) (`exp_tools/results/1213_biased_byeongdsu/configs/T17_k2000.yaml`; GT 없는 설정·장애물 5개·10랩·팀 노이즈 1배, 팀 지정 42 seed 첫 실행 O 31 / X 3 / S 8). 이전 기본 설정 (12/12): 실험 B59 = B46 + 시야 속도 제한(vis_decel 7) + num_samples 2000 (장애물 5개 10랩 18 seed 18/18 무충돌, 10랩 약 105~107 s; 50랩 18 seed 18/18 무충돌·무멈춤, 계산 7~8.4 ms/주기; 결과 `exp_tools/results/1211_biased/README.md`)

실험 스크립트: `bash exp_tools/tools/run_exp.sh <tag> obs=3 seed=301 eval=1 maxlaps=10 pose=pf` (기본으로 이 노드를 띄움)

## 알고리즘 (mppi_torch `mppi_mode: simple` + `sample_other_priors: True` 그대로)
매 주기 (40 Hz):
1. 이전 해 U (T×2: [조향, 속도])를 한 칸 앞으로 민다 (warm start)
2. K개 샘플 = U + 가우시안 잡음, 입력 한계로 자름. 마지막 샘플 = U 그대로, 그 앞 = null action(조향 0, 속도 0 = 직진 제동)
3. **앞쪽 n개 샘플은 보조 제어기(prior)가 덮어씀** — 각 예측 단계에서 그 샘플 자신의 예측 상태로 제어기를 돌림(폐루프). 이것이 Biased-MPPI의 핵심
4. 모든 샘플을 예측 → 비용 c_k
5. 가중치 w_k = exp(−(c_k − min c)/λ)/η,  U ← U + Σ w_k (u_k − U)   (prior 샘플도 같은 식으로 섞임)
6. λ 자동 조정: 유효 샘플 수 η > eta_u_bound → λ×0.9, η < eta_l_bound → λ×1.2
7. Savitzky-Golay 필터(창 9, 2차)를 거친 첫 입력을 /drive 로

공식 코드와 다른 점: U를 밀 때 마지막 칸을 반복 (torch.roll 은 첫 칸을 끝으로 돌림), 차량 모델·비용·보조 제어기는 이 차에 맞춰 새로 작성.

| 부분 | 내용 |
|---|---|
| 모델 | f1tenth_gym 과 같게: 조향은 3.2 rad/s 로 명령을 따라감, 속도는 a = clamp(4.755 (v_cmd − v), ±9.51), 기구학 자전거 모델 (휠베이스 0.33) |
| 장애물 | 라이다 점 → 차 기준 거리장 (0.05 m 격자, 정확한 EDT). 차체 = 원 3개 (−0.19, 0, 0.19 m, 반지름 0.17) |
| 비용 (단계마다) | 충돌 1e4, 여유 0.30 m 안쪽 300×(부족분)², 레이스라인 옆 거리 2×d², 속도 (v − 레이스라인 속도)², 방향 오차², 조향 변화율 |
| 보조 제어기 (prior) | 레이스라인 / 왼쪽 0.4 m / 오른쪽 0.4 m 로 옮긴 선을 따라가는 Pure Pursuit (레이스라인 속도), 레이스라인 PP (속도 절반) |

## 확인용 토픽
`/mppi/best_path`, `/mppi/candidate_paths` (`visualize_priors: true` 일 때 prior 예측 궤적, 초록 = 충돌 없음),
`/mppi/local_costmap` (`publish_costmap_every`), `/mppi/calculation_time` [ms], `/mppi/collision_rate`, `/mppi/cost`, `/mppi/speed`,
`/mppi/prior_weight` (prior 샘플이 받은 가중치 합), `/mppi/lambda`
