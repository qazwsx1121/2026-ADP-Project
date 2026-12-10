# Berlin End-to-End SAC

- 별도 구현은 `race_stack/berlin_rl/`. SB3 SAC, 3프레임 LiDAR 1D CNN과 차량/경로 MLP, 연속 조향·목표 속도 직접 발행. PF·센서 속도·IMU와 차량 기준 raceline만 actor에 입력한다. 학습 환경은 GT 진행량과 Race Manager의 무충돌 랩, 시뮬레이터 충돌을 보상 및 종료에 사용한다. `deploy.py`는 고정 TorchScript actor와 센서 구독만 로드한다.
- 기존 Gym 및 Race Manager 실행 파일을 headless로 호출한다. 각 에피소드에서 GT 리셋·PF 재초기화와 배치 갱신을 확인한다. 행동 발행 후 시각이 맞는 최신 센서 샘플을 받아 10 Hz 목표로 동작한다. ROS 비동기 인터페이스라 물리 엔진을 한 스텝씩 잠그는 실행은 적용되지 않았다.
- 보상·제어 주기·커리큘럼과 seed 목록은 `config.json`. 무장애물 저속부터 시작해 속도 및 1·3·5개 회피를 단계별로 검증하고, 마지막에 장애물 수 혼합과 센서 노이즈를 적용한다. 반복 미개선 시 학습 난도를 낮춘다. 최종 test seed는 모델 선택에 사용하지 않는다.
- CPU와 CUDA 양쪽 smoke에서 이동 약 2.05 m, 벽 충돌 후 리셋, 새 1개 장애물 배치, 실제 가중치 변경, 24회 업데이트, 체크포인트 복원 후 40 transitions·32 updates를 확인했다. 32-transition 전체 smoke는 CPU **2.94/s**, RTX 3080 CUDA **1.85/s**. 같은 실제 replay의 batch 64 업데이트 100회는 CPU **62.9/s**, CUDA **56.3/s**. 단일 시뮬에서는 CPU를 선택했다. 병렬 경험 수집은 미적용이며 별도 ROS domain을 사용한 CPU 학습과 smoke 공존은 확인했다.
- 기존 PyTorch 2.14.1+cpu, 별도 CUDA 경로는 PyTorch 2.8.0+cu128로 RTX 3080 텐서 연산을 확인했다. SB3 2.9.2와 Gymnasium 1.4.0은 `/home/misys/forza_ws/berlin-rl-deps`에 격리했다. CUDA 모듈은 형제 디렉터리 `berlin-rl-cuda`에 있다. ROS 자식은 원래 Python 의존성을 사용한다.
- 기존 Gym 래퍼의 reset 호환 문제는 학습용 Python 경로를 ROS 자식에서 제외해 해결했다. 간헐적인 PF 초기화 누락은 구독자 확인·ACK·리셋 후 위치 확인·제한된 재전송으로 교정했다. 초기 탐색은 벽 충돌이 있으며, 8~10초대 및 10랩 무충돌은 아직 검증 전이다. 신경망 파라미터는 고정 평가 시 온라인 업데이트하지 않는다.

## 실행 상태와 경로

실제 실행은 `berlin_rl/learner.py`를 `nohup setsid`로 분리했다. 기본 실행 디렉터리는 `/home/misys/forza_ws/berlin-rl-runs/main`.
- 현재 PID와 Stage, transitions, 업데이트, 처리량은 `status.json`.
- 로그는 `learner.log`, `sim.log`, `training.csv`, 검증 후 `validation.csv`, TensorBoard는 `tensorboard/`.
- 최근 체크포인트 포인터는 `latest.json`. 15분 간격으로 모델·optimizer·replay·RNG·커리큘럼을 저장하고 최근 2개를 유지한다. 재개 시 새 에피소드를 시작한다.
- 약 30분마다 검증하며 최고 단계 모델 경로는 `best.json`. 장거리 검증 최고는 `best-long.zip` 및 `best-long-actor/`. 목표 성능 검증 시 `target-achieved.zip`과 actor 파일을 별도 보존한다. 첫 검증 전에는 최고 모델 파일이 없다.
- 시뮬레이터/통신 오류는 제한적으로 재시작하고, 디스크·메모리·비정상 가중치 오류로 중단하면 마지막 정상 체크포인트를 보존한다. ROS bag을 기록하지 않는다.

## 명령

```bash
cd /home/misys/forza_ws/race_stack
berlin_rl/run.sh status
berlin_rl/run.sh logs
berlin_rl/run.sh tensorboard
berlin_rl/run.sh stop
berlin_rl/run.sh resume
berlin_rl/run.sh evaluate
```

`evaluate`는 최고 모델 생성 후 별도 domain에서 고정된 모델로 마지막 test seed를 평가한다. 최종 센서 전용 ROS 실행은 기존 시뮬 스택에서 `berlin_rl/run.sh deploy <actor-directory>`로 실행한다.

최종 확인 스냅샷은 PID `121734`(PPID 1, 독립 세션), Stage 1, CPU, 2,384 transitions·2,286 updates, **4.91 transitions/s**다. 실제 주 프로세스가 체크포인트의 2,157 transitions·2,060 updates에서 증가했다. 측정 시 learner CPU 약 28.5%, RSS 약 1.05 GiB, RTX 3080은 전체 장치 사용률 1%·264 MiB였고 learner는 CUDA를 사용하지 않았다. RViz 프로세스 0개. 최근 정상 체크포인트는 `checkpoints/2157-1796822589091348890/`.

2026-12-09 23:14 KST: `Unexpected GT discontinuity` 중단 후 마지막 정상 체크포인트(7,888 transitions)에서 재개했다. 기준선 투영을 이전 진행 위치 주변에서만 찾도록 수정하고, 실제 GT 좌표·메시지 시각의 비정상 점프는 별도로 검사한다. 정방향·정지·역방향·랩 경계 투영 테스트 통과. 중단된 에피소드의 원본 GT 좌표는 기록되지 않아 해당 오류가 투영점 이동이었는지는 미확정이다.
