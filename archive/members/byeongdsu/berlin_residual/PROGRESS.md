# PF + MPPI + PP + Residual SAC

- 별도 ROS domain 76과 실행 폴더 `/home/misys/forza_ws/berlin-residual-runs/main`을 사용한다. 기존 E2E 프로세스와 실험은 보존했다. PF 기준 드라이버와 CUDA 솔버는 `../berlin-teacher-experiments/baseline`의 보관본이다. Gym과 Race Manager는 제공 실행 파일을 사용한다.
- SAC는 센서 기반 입력으로 약 10 Hz에서 ±0.15 m/s의 속도 기준 보정 한 개를 출력한다. deterministic 초기 출력은 0이다. 보정은 MPPI 궤적 생성 전에 반영하고, 전체 속도 상한 6.2 m/s 및 기존 전방 여유 상한으로 제한한다. 기존 MPPI/PP 주기·충돌·제동 검사는 유지한다. MPPI+PP가 유일한 `/drive` 발행자다.
- `config.json`의 보상은 signed progress 2/m, GT 메시지 간 경과 시각 비용 0.5/s, 실제 유효 무충돌 랩 +10, 충돌 −50, 정체 −15, 조향 비용 0.03·(변화량/0.1)², 근접 비용 기본 0이다. 조향은 수신한 실제 /drive 명령 기준이다. GT와 장애물 배치 정보는 actor 관측에 포함하지 않는다. 현재 근접 비용, 보정 폭, 조향 행동 확장은 추가 성능 검증 대상이다.
- `training.csv` 및 `evaluation.csv`에 보상 항목별 합과 할인 누적값, 주행·충돌·정체·조향·기준 속도·보정·클리핑 비율·최종 명령 속도를 저장한다. `controls.csv`는 다운샘플한 실제 명령을 기록한다. 기준 속도는 같은 상태에서 산출한 보정 전 **MPPI 기준 속도**다. 보정이 없었을 경우의 PP 최종 명령은 별도 보정 0 검증에서 측정한다.
- 학습은 매 에피소드에 장애물 1/3/5개와 학습 seed를 섞는다. 검증은 별도 seed로 보정 0과 학습 후보를 각각 동일 조건에서 비교한다. 개별 조건의 완주·충돌·정체를 악화시키지 않고 전체 주행 점수를 개선한 모델만 보존한다. 최종 테스트 seed를 모델 선택에 쓰지 않는다.
- 현재 기준 시드 751701의 보정 0은 1/3/5개 모두 2랩 무충돌, 최단 15.619 / 15.879 / 17.070초. Smoke는 단일 /drive, 실제 보정 및 움직임, 초기 출력 0, 24 transitions·16 updates와 replay 체크포인트 재로드를 확인했다. 장거리 성능 개선은 미검증.

## 명령

작업 트리 루트에서 다음 명령을 사용한다.

```bash
berlin_residual/run.sh status
berlin_residual/run.sh logs
berlin_residual/run.sh stop
berlin_residual/run.sh resume
berlin_residual/run.sh evaluate
```

`evaluate`는 `best-residual.zip` 저장 이후에 사용한다. 학습과 같은 ROS 도메인을 사용하므로 먼저 학습을 중단하거나 `BERLIN_RESIDUAL_DOMAIN`을 별도로 지정한다. 최종 ROS 배치에는 생성된 residual 드라이버를 실행한 뒤 같은 도메인에서 `berlin_residual/run.sh deploy <best-residual-actor 경로>`를 사용한다. 이 실행에서는 고정 TorchScript actor가 센서와 적용 명령만 구독한다.

독립 학습 PID 132564는 PPID 1에서 실행된다. 시작 후 82 transitions·17 updates에서 121 transitions·56 updates로 증가했고, 예시 속도 보정 약 −0.137 m/s가 MPPI 기준 속도에 반영됐다. 로그는 `learner.log`, 준비된 actor 최고 경로는 검증 후 `best-residual.zip`, 주 체크포인트 포인터는 저장 후 `latest.json`이다.

주 비교 기준은 2047 시드·장애물 5개·PF+MPPI+PP 10랩 무충돌, 최단 16.49초, 합계 173.72초로 변경했다. 원본 드라이버 일치 및 아카이브 해시를 확인했다. 다음 검증에서 동일 조건으로 보정 0과 학습 후보를 각각 최대 10랩 비교하며, 역사적 기록을 넘기고 별도 검증 조건에서도 안전성 저하가 없는 후보만 최고 모델로 저장한다. 751701의 짧은 결과는 smoke 기준으로 보존한다.

정체 진단 후보는 *양의* 기준 속도 보정만 제한한다. 현재 차체와 전방 후보의 최소 여유가 0.35 m 이하면 양의 보정을 차단하고 0.60 m까지 완만히 허용한다. 좁은 통로 후보 구간에서는 양의 보정을 차단한다. 기존 PP 검사와 음의 보정은 유지한다. 별도 domain 78에서 고정된 저장 모델을 보정 0 / 기존 보정 / 새 제한으로 각각 두 번, 2047/5 최대 10랩으로 비교한다. 결과와 상세 플래너 로그는 `../berlin-residual-runs/diagnose.rvolPC/`. 현재 학습의 모델과 설정은 그대로 사용한다.
