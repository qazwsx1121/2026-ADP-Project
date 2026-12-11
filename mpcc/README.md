# mpcc — 1211_mpcc 작업본

팀원(byeongdsu) `members/byeongdsu/berlin_mpcc` (1210_berlin_mpcc)의 MPCC 를 복사해 성능을 개선하는 작업 폴더. 원본 폴더는 수정하지 않는다.

- `berlin_mpcc/`: 주행 노드와 라이브러리 (원본 복사본 + 수정). 실행 위치 `forza_main/planner/local_planners/berlin_mpcc` 는 이 폴더로의 심볼릭 링크.
  솔버 빌드 결과(`build/`)는 커밋하지 않음: `python3 build_solver.py` (약 2분).
- `tools/`: 원본 실험 도구 복사본.
- `exp/`: 순차 실험 도구 (한 번에 1회 주행).
  - `sim.sh start|stop`: Berlin 시뮬레이터 + 위치 추정 (ROS_DOMAIN_ID 30, berlin_model_odom)
  - `trial.sh CFG OBS SPEED LAPS SEED`: 1회 주행, 결과 한 줄을 `exp/results/CFG.txt` 에 추가
  - `sweep.sh CFG SPEED`: 장애물 5개 x seed 16개(2026 7 42 4001 4002 4003 11 100 5 13 21 33 77 123 555 999), 매 주행 시뮬레이터 새로 시작 x 10랩 (이미 있는 seed 건너뜀)
  - 상수 바꾸기: 환경변수 `BMPCC_<상수명>=값` (obstacles.py 모듈 상수, 시작 시 로그에 출력). 개발용
- 목표: 장애물 1/3/5개, 10랩까지 장애물·벽 무충돌 (평가: 10랩 또는 3분 → 랩 18 s 이하면 됨)
- 방침: 강화학습 없음, 파라미터 최적화 먼저.

## 기록
| 설정 | 내용 | 결과 파일 |
|---|---|---|
| base_v8 | 원본 그대로, 최고 속도 8 m/s | `exp/results/base_v8.txt` |
| A_v6_obs35 | 최고 속도 6, 장애물 근처 상한 3.5 m/s | `exp/results/A_v6_obs35.txt` |
| B_v6_obs35_m12 | A + 장애물 옆 여유 0.06 → 0.12 m | `exp/results/B_v6_obs35_m12.txt` |
| C2 / F2 / G_clip | 측면 선택 체인 DP, 장애물 근처 속도 이득, 초기 상태 clip + 정지 탈출 | `C2_*`, `F2_*`, `G_clip_*` (장애물 5개 10랩 무충돌 7, 7, 9 /16) |
| H1 / H2 | LOCK_BREAK_COST 15 / + WEAVE_SPEED_MIN 2.0 | 6, 9 /16 |
| I1 | + 곡률 반경 도달 폭 제한 (MIN_TURN_RADIUS 0.85) | 3 /16 → 기본값 끔 |
| J1 / J2 | H2 + 최고 속도 5 / + 출발 속도 램프 | 10, 10 /16 |
| K1 / K2 | 장애물 근처 속도 이득 1.0 / 0.8 | 실패 seed 일부, 9 /16 |
| L1 / L2 | J2 + 곡률 앞모서리 보정 (CURVE_FRONT 0.4) / + 비동기 로그 | 8, **12** /16 |
| M1 | L2 설정을 코드 기본값으로 (환경변수 없음) | **11** /16 |
| N1 | M1 + 맵 기반 경계 (MAP_BOUNDS 1) | 10 /16 → 기본값 끔 |

### 수정 요약 (1211_mpcc)
- `mpcc.py`: 단계 0 상태를 하드 한계(조향 ±0.4189, 0≤v≤v_max)로 clip (IPOPT Infeasible 대량 발생 원인), 정지 국소해 탈출(rollout 초기값 재시도), 출발 속도 램프 설정값.
- `obstacles.py`: 측면 선택 체인 DP, 곡률 앞모서리 보정 `CURVE_FRONT` (급커브에서 차 앞부분 바깥 모서리가 접선 모델보다 κL²/2 만큼 바깥 → 바깥 경계만 좁힘), 기본값 OBS_SPEED_MAX 3.5 / LOCK_BREAK_COST 15 / WEAVE_SPEED_MIN 2.0. 실험 후 끈 기능: `MIN_TURN_RADIUS`, `MAP_BOUNDS`.
- `mpcc_node.py`: 출발 2 s 속도 램프(시작 직후 PF 지연으로 벽 충돌), 로그를 전용 스레드로 (stdout 쓰기가 막히면 solver·명령 스레드가 함께 수 초 멈추고 차가 마지막 명령으로 벽에 충돌하던 문제), `--speed` 기본값 5.
- `exp/trial.sh`: 매 주행 전후 시뮬레이터 정지, 남은 race manager 스포너·채점 노드 정리(도메인 30만; 남아 있으면 다음 주행에 장애물이 이중으로 생김).
