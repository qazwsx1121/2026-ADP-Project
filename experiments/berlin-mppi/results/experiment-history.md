# Berlin MPPI 실험 기록

개발 환경에 남아 있는 Race Manager 결과를 정리했다. 시험마다 설정과 종료 조건이 다를 수 있다. 완주 수가 적은 기록에는 계획된 랩 수에서 종료한 경우와 주행이 중단된 경우가 모두 포함된다. 마지막 정지 메시지는 일시적인 정지도 포함하며 해당 시험의 최종 종료 사유를 뜻하지 않는다. 대시는 기록이 없는 항목이다.

| 실험 | Seed | 장애물 | 완주 | 최단 랩(초) | 충돌 | 마지막 경로 관련 정지 메시지 |
|---|---:|---:|---:|---:|---:|---|
| 6-2/obs5-6.2 | 2026 | 5 | 0 | — | 0 | MPPI predicted path too short |
| 6-2/obs5-6.2-retry | 2026 | 5 | 2 | 21.26 | 0 | — |
| clearance/obs1 | 2026 | 1 | 1 | 41.78 | 0 | — |
| clearance/obs3 | 2026 | 3 | 1 | 42.09 | 0 | — |
| clearance/obs5 | 2026 | 5 | 1 | 42.01 | 0 | — |
| dev-evaluation/obs5-8.0 | 2026 | 5 | 1 | 21.21 | 0 | MPPI predicted path too short |
| dev-evaluation/obs5-8.0-creep | 2026 | 5 | 1 | 21.37 | 0 | MPPI predicted path too short |
| dev-evaluation/obs5-8.0-micro | 2026 | 5 | 1 | 21.54 | 0 | MPPI predicted path too short |
| dev/obs0 | 2026 | 0 | 0 | — | 0 | — |
| dev/obs0 | 2026 | 0 | 1 | 54.889 | 0 | — |
| dev/obs1 | 2026 | 1 | 1 | 55.25 | 0 | — |
| dev/obs3 | 2026 | 3 | 0 | — | 0 | — |
| dev/obs5 | 2026 | 5 | 0 | — | 0 | — |
| fast/obs5-4.2 | 2026 | 5 | 2 | 32.78 | 0 | — |
| higher-speed/obs5-2.2 | 2026 | 5 | 2 | 34.2 | 0 | — |
| higher-speed/obs5-2.4 | 2026 | 5 | 2 | 33.7 | 0 | — |
| large-step/obs5-3.0 | 2026 | 5 | 2 | 32.96 | 0 | — |
| obs0-10lap/run | 2026 | 0 | 10 | 11.541 | 0 | — |
| obs0-3lap/run | 2026 | 0 | 3 | 11.66 | 0 | — |
| obs0-fast/run | 2026 | 0 | 1 | 13.79 | 0 | — |
| obs0-faster/run | 2026 | 0 | 1 | 12.72 | 0 | — |
| obs0/run | 2026 | 0 | 1 | 16.491 | 0 | — |
| pace/obs5-5.0 | 2026 | 5 | 0 | — | 0 | MPPI rejected the predicted path |
| pace/obs5-5.0-retry | 2026 | 5 | 2 | 27.04 | 0 | — |
| recovery/early-fast-2026-5 | 2026 | 5 | 4 | 18.03 | 0 | — |
| recovery/early-fast-2047-1 | 2047 | 1 | 5 | 17.34 | 0 | MPPI rejected the predicted path |
| recovery/early-fast-2047-3 | 2047 | 3 | 1 | 19.54 | 0 | MPPI rejected the predicted path |
| recovery/early-fast-2047-5 | 2047 | 5 | 1 | 19.88 | 0 | MPPI rejected the predicted path |
| recovery/early-faster-2026-5 | 2026 | 5 | 4 | 16.63 | 0 | MPPI rejected the predicted path |
| recovery/early-faster-2047-5 | 2047 | 5 | 2 | 18.88 | 0 | MPPI rejected the predicted path |
| rviz/obs5 | 2026 | 5 | 2 | 21.28 | 0 | — |
| sensor/obs1 | 2026 | 1 | 1 | 41.73 | 0 | — |
| sensor/obs3 | 2026 | 3 | 0 | — | 0 | — |
| sensor/obs5 | 2026 | 5 | 0 | — | 0 | — |
| speed-sweep/obs1-2.0 | 2026 | 1 | 2 | 34.58 | 0 | — |
| speed-sweep/obs3-2.0 | 2026 | 3 | 2 | 34.65 | 0 | — |
| speed-sweep/obs5-1.6 | 2026 | 5 | 2 | 38.56 | 0 | — |
| speed-sweep/obs5-1.8 | 2026 | 5 | 2 | 36.51 | 0 | — |
| speed-sweep/obs5-2.0 | 2026 | 5 | 2 | 34.77 | 0 | — |
| stability/early-2026-5 | 2026 | 5 | 4 | 20.81 | 0 | — |
| stability/early-2031-5 | 2031 | 5 | 4 | 20.29 | 0 | — |
| stability/early-fast-2026-5 | 2026 | 5 | 4 | 18.019 | 0 | MPPI rejected the predicted path |
| stability/early-fast-2031-1 | 2031 | 1 | 10 | 17.37 | 0 | — |
| stability/early-fast-2031-3 | 2031 | 3 | 9 | 17.42 | 0 | MPPI rejected the predicted path |
| stability/early-fast-2031-5 | 2031 | 5 | 4 | 17.679 | 0 | MPPI rejected the predicted path |
| stability/early-faster-2026-5 | 2026 | 5 | 0 | — | 0 | MPPI predicted path too short |
| stability/early-faster-2031-5 | 2031 | 5 | 4 | 16.33 | 0 | MPPI rejected the predicted path |
| stability/long-early-2031-1 | 2031 | 1 | 8 | 20.15 | 0 | — |
| stability/long-early-2031-3 | 2031 | 3 | 7 | 20.291 | 0 | MPPI rejected the predicted path |
| stability/long-early-2031-5 | 2031 | 5 | 7 | 20.35 | 0 | MPPI rejected the predicted path |
| stability/long-early-2047-1 | 2047 | 1 | 5 | 20.26 | 0 | MPPI rejected the predicted path |
| stability/long-early-2047-3 | 2047 | 3 | 4 | 20.69 | 0 | MPPI predicted path too short |
| stability/long-early-2047-5 | 2047 | 5 | 4 | 20.89 | 0 | MPPI predicted path too short |
| stability/long-early-fast-2031-5 | 2031 | 5 | 8 | 17.85 | 0 | MPPI rejected the predicted path |
| stability/long-early-fast-2047-1 | 2047 | 1 | 5 | 17.42 | 0 | MPPI rejected the predicted path |
| stability/long-early-fast-2047-3 | 2047 | 3 | 4 | 17.99 | 0 | MPPI predicted path too short |
| stability/long-early-fast-2047-5 | 2047 | 5 | 4 | 18.32 | 0 | MPPI predicted path too short |
| stability/tracking-2026-5 | 2026 | 5 | 4 | 20.68 | 0 | — |
| stability/tracking-2031-5 | 2031 | 5 | 2 | 21.98 | 0 | MPPI predicted path too short |
| tuning/baseline-6.2-2026-5 | 2026 | 5 | 1 | 21.48 | 0 | MPPI predicted path too short |
| tuning/baseline-8.0-2026-5 | 2026 | 5 | 1 | 21.25 | 0 | MPPI rejected the predicted path |
| tuning/baseline-8.0-2031-5 | 2031 | 5 | 4 | 20.859 | 0 | MPPI rejected the predicted path |
| tuning/consistent-8.0-2026-5 | 2026 | 5 | 1 | 21.3 | 0 | MPPI predicted path too short |
| tuning/consistent-8.0-2031-1 | 2031 | 1 | 4 | 20.16 | 0 | — |
| tuning/consistent-8.0-2031-3 | 2031 | 3 | 4 | 20.17 | 0 | — |
| tuning/consistent-8.0-2031-5 | 2031 | 5 | 4 | 20.4 | 0 | — |
| tuning/preview-8.0-2026-5 | 2026 | 5 | 1 | 22.48 | 0 | MPPI predicted path too short |
| tuning/preview-8.0-2031-1 | 2031 | 1 | 4 | 20.43 | 0 | — |
| tuning/preview-8.0-2031-3 | 2031 | 3 | 4 | 20.37 | 0 | — |
| tuning/preview-8.0-2031-5 | 2031 | 5 | 4 | 21.34 | 0 | MPPI rejected the predicted path |
| view/obs5 | 2026 | 5 | 4 | 16.75 | 0 | MPPI rejected the predicted path |
