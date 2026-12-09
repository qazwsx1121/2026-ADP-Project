# 12/10 Biased-MPPI (브랜치 1210_biasedmppi)

사용자 요청: SVG-MPPI 조향제어를 모두 지우고 tud-amr/biased-mppi (tud-amr/mppi_torch) 의 Biased-MPPI 로 시험.
결정 (사용자 선택): 노드 전체를 새로 작성, 알고리즘은 C++로 옮김 (평가 PC i5-8500 계산 시간).
- `svg_mppi/`, `proj-svg_mppi/` 삭제 (git 기록에는 남음, exp/robust-1208 · 1209_v3 브랜치에 그대로)
- 새 패키지 `biased_mppi/` (설명: biased_mppi/README.md)
- run_exp.sh 기본 컨트롤러 = biased_mppi

비교 기준: C24 (1209_v3 제출본) — 비교 seed o3 5/5 140.6 s, o5 5/5 145.5 s, 처음 보는 배치 43/45.

## B0 첫 버전 (가중치 조정 없음)
| 시험 | 결과 |
|---|---|
| o3 seed 301, 2랩, pf | 2/2 충돌 없음, 랩 18.8 / 17.7 s (C24 약 14 s), 계산 2.4~3.9 ms (i7-10700K, 4스레드) |

- 속도: 실제 평균 약 2.7 m/s, 명령 속도가 레이스라인 속도(배율 전)의 약 45 %. 샘플 충돌 비율 20~60 % (조향 잡음 표준편차 0.2 rad 가 큼).
- λ 는 1 → 약 12~22 로 자동 조정, prior 가중치 합 0.03~0.13 (출발 직후 1.0).
