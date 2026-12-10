# berlin_rl — End-to-End SAC 강화학습 (byeongdsu)

> **최종 코드에 포함되지 않음.** MPPI([`berlin_mppi`](../berlin_mppi/))의 속도 한계를 넘기 위해 시도한 중간 결과물입니다.

## 무엇을 했나

- 신경망 하나가 센서 입력에서 조향과 목표 속도를 직접 출력하는 End-to-End 정책을 SAC로 학습했습니다.
- 입력: LiDAR 3프레임(1D CNN), PF 위치·센서 속도·IMU, 차량 기준 레이스라인(MLP).
- 출력: 연속 조향각, 목표 속도. 약 10 Hz로 `/drive`를 발행합니다.
- 학습 환경: 제공된 Gym과 Race Manager를 headless로 실행합니다. 에피소드마다 리셋, PF 재초기화, 장애물 재배치를 합니다.
- 커리큘럼: 장애물 없는 저속에서 시작해 속도를 올리고, 이어서 장애물 1·3·5개로 넘어가도록 설계했습니다(`config.json`).
- 체크포인트, 검증, 재개, 장애 복구를 자동화했습니다(`learner.py`, `run.sh`).

## 파일

| 파일 | 내용 |
|---|---|
| `learner.py` | SAC 학습 루프, 커리큘럼, 체크포인트, 검증 |
| `environment.py` | Gym/Race Manager를 감싼 학습 환경 (보상, 종료, 리셋) |
| `sensors.py` | 관측 생성 (센서 토픽만 사용) |
| `deploy.py` | 학습된 actor(TorchScript)를 고정 가중치로 실행하는 주행 노드 |
| `smoke.py`, `headless.launch.py`, `run.sh`, `config.json` | 동작 확인, 실행, 설정 |
| `PROGRESS.md` | 당시 작업 기록 원본 |
| `results/` | `validation.csv`(검증 56회), `training.csv`, `best.json` |

학습 실행 폴더(체크포인트와 replay buffer, 약 680 MB)는 용량 때문에 올리지 않았습니다.

## 외부 프레임워크

- Stable-Baselines3 2.9.2 (SAC), Gymnasium 1.4.0, PyTorch (CPU 학습)
- 학습 의존성은 ROS 환경과 분리한 별도 경로에 설치했습니다.

## Ground Truth 사용 여부

- **학습에서만 사용:** `environment.py`가 보상(진행량)과 리셋에 `/car_state/odom_GT`, 장애물 배치 확인에 `/sim/obstacles`를 씁니다. 교수님 안내의 "학습 과정에서는 GT 사용 가능"에 해당합니다.
- **주행(deploy)에서는 사용 안 함:** `sensors.py`는 `/scan`, `/pf/pose/odom`, `/early_fusion/odom`, `/vesc/sensors/imu/raw`, `/drive`만 구독합니다.

## 결과

- 학습량: 약 34만 transition.
- `results/validation.csv`, 검증 56회:
  - 모두 장애물 0개 단계입니다(장애물 단계까지 진행하지 못함).
  - 최대 2랩, 최고 랩 22.51 s, 벽 충돌 5회.
  - 비교: 같은 시기 MPPI 스택은 장애물 없이 11.09 s였습니다.

## 한계 (중단한 이유)

- 장애물 없는 단계에서도 랩타임이 MPPI의 약 2배였습니다.
- 학습이 ROS 비동기 시뮬레이션에 묶여 있어 수집 속도가 느렸습니다(단일 시뮬레이터, 물리 스텝 동기화 불가).
- 남은 기간 안에 장애물 회피까지 학습하기 어렵다고 판단해 중단했습니다. 대신 기존 스택 위에 작은 보정만 학습하는 [`berlin_residual`](../berlin_residual/)로 넘어갔습니다.
