# berlin_mppi — PF + CUDA MPPI + Pure Pursuit (byeongdsu)

> **최종 코드에 포함되지 않음.** 최종 접근법을 고르기 전에 시도한 중간 결과물입니다. 이 결과에서 한계를 확인한 뒤 강화학습([`berlin_rl`](../berlin_rl/), [`berlin_residual`](../berlin_residual/))을 시도했고, 이후 MPCC([`berlin_mpcc`](../../../../berlin_mpcc/))로 넘어갔습니다.

## 무엇을 했나

- 출발점: 팀 SVG-MPPI + Pure Pursuit의 랩타임이 느려서, GPU 병렬 MPPI로 교체를 시도했습니다.
- 구조: 파티클 필터 위치 → CUDA MPPI가 장애물을 피하는 로컬 경로를 생성 → Pure Pursuit가 그 경로를 따라가며 `/drive`를 발행합니다.
- 장애물: LiDAR 점을 지도 거리장과 합쳐 MPPI 비용에 넣었습니다.
- 추가한 것:
  - 좁은 통로 후보
  - Pure Pursuit 전환과 제동 조건 스윕
  - 차체 여유 기반 경로 복구 (현재 위치가 이미 여유 0.19 m 안에 있을 때 생기는 교착 수정)

## 파일

| 파일 | 내용 |
|---|---|
| `solver.cu`, `bicycle.cuh` | MPPI-Generic 기반 MPPI 솔버(공유 라이브러리)와 차량 모델. 직접 작성 |
| `solver_legacy.cu` | 이전 버전 솔버 (비교용) |
| `driver.py` | ROS2 주행 노드: PF 위치, LiDAR 장애물, MPPI 호출, Pure Pursuit, 제동 검사. 직접 작성 |
| `drive.py`, `smoke.cu` | 초기 드라이버, 솔버 단독 테스트 |
| `CMakeLists.txt` | 빌드 (`../MPPI-Generic`을 하위 디렉터리로 사용) |
| `gt_teacher/` | GT 교사 파라미터 탐색 (아래 GT 항목 참고) |
| `notes/` | 당시 작업 기록 원본 (`PROGRESS.md`, `PROJECT_HANDOFF.md`) |
| `results/` | ROS 측정 집계 (`index.csv`, `limit-counts.csv`), 빌드 입력 해시 |

## 외부 코드

- [MPPI-Generic](https://github.com/ACDSLab/MPPI-Generic) (BSD 2-Clause, Georgia Tech). 커밋 `abcd1ab`(v0.9.0-5)을 race_stack의 `planner/local_planners/MPPI-Generic`에 submodule로 두고 사용했습니다. 이 저장소에는 복사하지 않았습니다.
- 위 표의 나머지 파일은 직접 작성했습니다.

## Ground Truth 사용 여부

- 주행 노드 `driver.py`는 `/scan`, `/pf/pose/odom`, `/map`, `/global_waypoints`만 구독합니다. GT 토픽을 쓰지 않습니다.
- `gt_teacher/tune_teacher.py`는 `/car_state/odom_GT`, `/sim/obstacles`를 입력으로 쓰는 "GT 교사"로 파라미터를 탐색하는 도구입니다. 학습·탐색 단계에서만 썼고 주행에는 사용하지 않습니다.

## 결과 (ROS + F1TENTH Gym, 최대 180초 / 10랩)

`results/index.csv`:

| 시드 | 장애물 | 무충돌 랩 | 최고 랩 (s) | 랩 합계 (s) | 충돌 |
|---|---:|---:|---:|---:|---:|
| 2026 | 1 | 10 | 15.72 | 163.8 | 0 |
| 2026 | 3 | 4 | 17.11 | 69.8 | 0 (5번째 랩 회피 중 정지) |
| 2026 | 5 | 9 | 16.51 | 160.0 | 0 |
| 2031 | 1 | 10 | 15.33 | 160.7 | 0 |
| 2031 | 3 | 10 | 16.84 | 175.5 | 0 |
| 2031 | 5 | 9 | 17.22 | 161.1 | 0 |
| 2047 | 1 | 10 | 15.87 | 164.7 | 0 |
| 2047 | 3 | 10 | 16.35 | 173.8 | 0 |
| 2047 | 5 | 9 | 16.64 | 163.3 | 0 |

- 장애물이 없는 트랙에서는 10랩 최고 11.09 s를 기록했습니다(속도 상한 9.4). 속도 상한 10.0에서는 10.97 s까지 나왔지만 벽 충돌이 1회 있었습니다.
- 같은 시드 2047, 장애물 5개에서 별도 설정으로 10랩 무충돌, 최고 16.49 s를 기록했습니다(`notes/PROJECT_HANDOFF.md`).

## 한계 (다음 접근법으로 넘어간 이유)

- 장애물이 있으면 랩이 15~17 s에 머물러, 목표(8 s대)와 차이가 컸습니다.
- 5개 조건에서는 10랩이 180 s 안에 겨우 들어가거나 9랩에서 끝났습니다.
- 로그 분석 결과, 속도를 정한 요인은 전역 상한(약 1%)이 아니라 곡률(약 48%)과 여유 제한(약 51%)이었습니다. 원인 후보는 GPU 계산 속도보다 MPPI 회피 경로와 Pure Pursuit 추종 사이의 불일치였습니다(상관관계 분석, 원인 확정은 아님).
- 좁은 틈에서 저속으로 기어가다 멈추는 문제가 남았습니다.
