# berlin_residual — PF + MPPI + PP 위 Residual SAC (byeongdsu)

> **최종 코드에 포함되지 않음.** End-to-End 학습([`berlin_rl`](../berlin_rl/))이 느려서, 기존 MPPI 스택([`berlin_mppi`](../berlin_mppi/)) 위에 작은 보정만 학습하는 방식으로 바꿔 시도한 중간 결과물입니다.

## 무엇을 했나

- 기존 PF + CUDA MPPI + Pure Pursuit는 그대로 두었습니다. `/drive`를 발행하는 노드는 여전히 MPPI+PP 하나입니다.
- SAC 정책은 약 10 Hz로 **기준 속도 보정 한 값(±0.15 m/s)** 만 출력합니다.
- 정책의 초기 출력은 0이라, 학습 전 동작은 기존 스택과 같습니다.
- 보정은 MPPI 궤적 생성 전에 반영합니다. 전체 속도 상한 6.2 m/s와 기존 전방 여유 상한으로 다시 제한하고, 기존 충돌·제동 검사도 그대로 둡니다.
- 보상(`config.json`):

| 항목 | 값 |
|---|---|
| 진행량 | +2/m |
| 경과 시간 | −0.5/s |
| 무충돌 랩 | +10 |
| 충돌 | −50 |
| 정체 | −15 |
| 조향 변화 | 비용 |

## 파일

| 파일 | 내용 |
|---|---|
| `train.py` | residual SAC 학습 (`../berlin_rl/environment.py` 재사용) |
| `driver_patch.py` | MPPI 드라이버에 보정 입력(`/residual/action`)을 넣는 패치 |
| `deploy.py` | 학습된 actor 고정 실행 |
| `diagnose.py`, `run.sh`, `config.json` | 진단, 실행, 설정 |
| `PROGRESS.md` | 당시 작업 기록 원본 |
| `results/` | `validation.csv`, `evaluation.csv`, `training.csv` |

학습 실행 폴더(약 680 MB)는 용량 때문에 올리지 않았습니다.

## Ground Truth 사용 여부

- **학습에서만 사용:** 보상의 진행량과 시간 계산에 GT를 씁니다(`berlin_rl/environment.py`).
- **actor 관측과 주행에는 사용 안 함:** GT와 장애물 배치 정보는 actor 입력에 들어가지 않습니다.

## 결과 (`results/`)

| 장애물 | 보정 0 (기존 스택, 시드 751701) | Residual SAC 검증 최고 랩 | 최대 랩 수 | 충돌 |
|---|---:|---:|---:|---:|
| 1 | 15.619 s | 15.16 s | 3 | 0 |
| 3 | 15.879 s | 15.61 s | 3 | 0 |
| 5 | 17.070 s | 16.00 s | 10 | 1 |

- 보정 0 값은 2랩 기준 최단 랩입니다(`PROGRESS.md`).
- 장애물 1·3개 검증은 2~3랩씩만 돌렸습니다.

## 한계 (중단한 이유)

- 개선 폭이 0.3~1.1 s로 작았습니다. 랩타임이 여전히 15 s대였고, 목표(8 s대)와 차이가 컸습니다.
- 보정 폭이 ±0.15 m/s라 구조적으로 큰 개선이 어렵습니다. 그렇다고 폭을 넓히면 기존 스택의 안전 검사와 충돌합니다.
- 기반 스택(MPPI+PP)의 한계(회피 경로와 추종의 불일치)가 그대로 남습니다. 그래서 계획과 제어를 하나의 최적화로 푸는 MPCC([`berlin_mpcc`](../../../../berlin_mpcc/))로 방향을 바꿨습니다.
