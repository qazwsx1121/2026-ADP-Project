# GT Teacher 자동 최적화

## 변경 파일

- `tune_teacher.py`는 Optuna와 기존 `run_trial.py`를 연결한다. PF·GT 모드를 분리하며, 짧은 탐색은 2047/2031에서 장애물 1·3·5개, 최종 검증은 2026/2111에서 동일 후보로 각각 장애물 1·3·5개를 최대 180초 또는 10랩 실행한다. 기본 탐색은 주행 파라미터이며 `--solver-search`를 추가하면 CUDA horizon과 비용까지 탐색한다. PP 제동 검사, 충돌 반경, 후진 제한은 유지했다.
- `../berlin-teacher-experiments/baseline/`에 PF 16.49초·10랩 드라이버, 결과 JSON, GT 교사, nominal ABI 솔버, 핵심 CUDA 소스와 기존 실험 도구를 복사했다. `SHA256SUMS`로 원본 고정. `collect.sh`의 순차 수집 방식과 기존 실행기를 사용하고, bag이 닫힌 뒤 기존 `summarize.py`·`limit_counts.py`로 호환 CSV를 생성한다. 보관한 `collect.sh` 자체는 과거 임시 경로를 참조한다.
- 실행별 `config.json`, 드라이버, 로그와 Race Manager JSON, 모드별 `study.sqlite`, `runs.sqlite`, `results.csv`를 저장한다. 같은 명령을 다시 실행하면 완료된 탐색은 유지되고 새 trial이 추가된다. 검증은 같은 후보의 완료 조건을 건너뛴다. 프로세스 잠금과 `/drive` 검사로 단일 시뮬레이터에서 순차 실행한다.
- `--record`는 PF·GT·LiDAR·전역 기준선·타임스탬프가 붙은 교사 로컬 경로(웨이포인트 목표 속도 포함)·제어 명령·장애물 배치를 같은 bag에 기록한다. 잡음/시간차를 고려한 후처리 정렬 및 학습 샘플 변환은 남아 있다. 기록 중 SQLite에는 접근하지 않는다.

## 테스트

- 기존 기준 SHA 검증과 PF/GT 드라이버 생성 검증. baseline horizon 30 및 재빌드 horizon 32·충돌비용 12000·여유 가중치 95에서 nominal ABI CUDA 호출과 유한 배열 출력 확인. Optuna 5.1.0 설치. PyTorch 2.14.1+cpu는 CUDA 미지원이며 MPPI CUDA 솔버와 별개다.
- GT smoke 최초 호출은 ROS discovery에서 `/drive`가 확인되지 않아 종료됐다. 재시도는 2047/장애물 3개에서 첫 랩 장애물 충돌(8.18초)로 종료. 탐색 결과와 실패 원인이 SQLite/CSV에 저장됐고, 닫힌 bag에서 요청한 7개 토픽의 메시지와 기존 CSV 생성까지 확인했다. 기존 GT 교사의 3랩 무충돌 기록은 이번 smoke에서 재현되지 않았다. 대규모 탐색과 학습은 수행하지 않았다.

## 실행

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch stack_master berlin_sim_launch.xml
```

별도 터미널에서 동일한 ROS 환경을 로드한다. 이미 실행 중인 Berlin 시뮬레이터는 재사용한다.

```bash
python3 tune_teacher.py --mode gt --smoke --record
python3 tune_teacher.py --mode gt --trials 5
python3 tune_teacher.py --mode gt --validate --record
# PF 탐색
python3 tune_teacher.py --mode pf --trials 5
```

탐색과 검증은 파일로 유지된다. CUDA 재빌드 탐색을 시작하려면 **첫 탐색부터** `--solver-search`를 붙인다. 같은 모드의 기존 탐색을 재개할 때는 `--short-laps`와 `--solver-search`를 처음과 동일하게 지정한다. 검증은 완주 수·충돌·정체·최단 랩을 함께 판단하며, smoke 성적으로 교사 설정을 채택하지 않는다.

## GT 탐색 기준 Trial 0

기본 설정으로 짧은 3조건을 모두 완료했다. 2047/5 최단 18.431초, 2031/1 최단 16.211초, 2031/3 최단 16.820초. 각 2랩 무충돌·정체 0회. 결과는 `../berlin-teacher-experiments/gt-tune/results.csv` 및 같은 폴더의 `study.sqlite`. 이 비교군에는 bag 기록을 켜지 않았다.

## GT 입력 분리 비교

`tune_teacher.py --privileged-inputs`는 GT 위치·yaw·속도·각속도를 읽고 수신 시점까지 최대 60 ms 보정한다. 현 배치 PoseArray의 위치·yaw와 일치하는 큐브 Marker의 길이·폭을 시간·위치로 매칭해 Berlin 정적 지도와 결합한다. PF는 계속 실행한다. bag으로 IMU·LiDAR·PF·GT·현재 장애물 및 교사 로컬 경로를 함께 기록한다.

2047/요청 5개(첫 랩 실제 4개, 이후 5개)에서 PF+LiDAR 3랩·16.980초, GT 자차+LiDAR 3랩·17.340초, 완전 GT 1랩·19.280초 후 정체, 충돌은 모두 0회. 완전 GT의 자세 메시지 나이는 콜백 중앙값 99.5 ms, bag 수신 중앙값 8.9 ms. 관측 차이의 원인은 추가 검증 대상이다. `../berlin-teacher-experiments/input-ablation/results.csv`와 bag 참고. GT 구독 QoS 비교를 포함한 Optuna 탐색은 `gt-synced-tune`에서 진행한다.

## PP lookahead 최적화

단독 MPPI 실험은 2047/5에서 1랩 33.52초 후 벽 충돌. 다시 2.5초 완전 GT MPPI+PP로 복귀했다. `--pp-lookahead`는 기존 PP, 제동 예측, 경로 진입 검사에 동일한 lookahead를 적용하고 두 계수만 탐색한다. PP arc 차단 주기 및 빠른 조향 변화 방향 반전/분을 추가로 저장한다. 초기 비교는 기준 (0.25, 0.21), 긴 (0.27, 0.23), 짧은 (0.23, 0.19)이며, 최종 검증은 단기 무충돌 완주와 기준 대비 조향 지표 개선을 만족한 후보에서만 실행한다. 결과는 `../berlin-teacher-experiments/gt-synced-pp-lookahead-tune/`.

## GT 공동 파라미터 탐색

`python3 tune_teacher.py --mode gt --privileged-inputs --gt-joint --trials 5 --validate --validate-if-improved`로 별도 Optuna 연구를 시작했다. 2.5초 기준, 2.0초 대조 후보부터 실행하며, 이후 곡률·기준 가감속·여유 기반 속도·통로 속도·재가속·lookahead·MPPI horizon 및 비용을 공동 탐색한다. 차체 반경·제동 검사·최대속도는 고정한다. 결과와 재개 상태는 `../berlin-teacher-experiments/gt-synced-joint-tune/`. 동일 명령의 `--trials` 수는 추가 탐색 횟수다.

## GT 고속 탐색

`--gt-speed`는 완전 GT·40스텝 MPPI+PP의 별도 연구다. 6.2 m/s 기준, 6.8 m/s 상한 단독, 6.8 m/s와 횡가속도·기준 가감속 동시 변경으로 시작한다. 이후 6.2~7.4 m/s 상한과 곡률·가감속·전방 여유 기반 감속값을 탐색한다. 조향 추종·제동 검사와 차체 기준은 그대로 적용한다. 단기 통과 및 종합·조향 지표 개선 후보는 새 시드 2201/2207의 장애물 1/3/5개에서 최대 10랩 검증한다. 결과는 `../berlin-teacher-experiments/gt-synced-speed-tune/`. 실행 명령은 `python3 tune_teacher.py --mode gt --privileged-inputs --gt-speed --trials 5 --validate --validate-if-improved`.

## 2111 장애물 5개 회피 복구

8번째 랩 정체 bag을 복원한 전진 탐색에서 정지 자세와 0.5 m 앞에서는 후보를 못 찾았다. 약 2 m 앞에서는 4.2 m 후보가 나왔고, 초기 조향 0 가정의 PP 롤아웃(목표 0.95 m/s)은 모델상 차체 중심 원 여유 0.25 m로 통과했다. 실제 주행의 통과 증명과는 구분한다. 재현 코드 `../berlin-teacher-experiments/gt-development/analysis/replay_2111.py`. `teacher_recovery.py`는 장애물 배치와 현재 상태만으로 전진 후보를 찾는다. 실험 드라이버는 후보의 점유·조향·제동 검사와 추종 검사를 유지한다. 첫 실주행은 복구 경로가 사용되기 전 벽 충돌, 워밍업을 적용한 재시도와 조건부 경로 유지 후보를 연결했다. 2026/5의 5번째 랩은 사용자 요청에 따라 반복 검증을 생략했다.

2111/5 복구 후보 반복은 초기 벽 충돌 후 7랩·17.190초 정체, 이어 2랩·18.591초 정체. 경로 유지 후보와 연속 장애물 접근 시 조기 감속 후보, 별도 PP 조향 변화율 제한(2.8 rad/s) 후보를 단일 시뮬레이터 잠금으로 순차 실행한다. 조향 제한 후 실제 발행할 궤적을 다시 검사하며 기존 충돌 여유는 유지한다. 기존 최상 버전은 보존한다.
