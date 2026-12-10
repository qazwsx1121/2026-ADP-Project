# mpcc — 1211_mpcc 작업본

팀원(byeongdsu) `members/byeongdsu/berlin_mpcc` (1210_berlin_mpcc)의 MPCC 를 복사해 성능을 개선하는 작업 폴더. 원본 폴더는 수정하지 않는다.

- `berlin_mpcc/`: 주행 노드와 라이브러리 (원본 복사본 + 수정). 실행 위치 `forza_main/planner/local_planners/berlin_mpcc` 는 이 폴더로의 심볼릭 링크.
  솔버 빌드 결과(`build/`)는 커밋하지 않음: `python3 build_solver.py` (약 2분).
- `tools/`: 원본 실험 도구 복사본.
- `exp/`: 순차 실험 도구 (한 번에 1회 주행).
  - `sim.sh start|stop`: Berlin 시뮬레이터 + 위치 추정 (ROS_DOMAIN_ID 30, berlin_model_odom)
  - `trial.sh CFG OBS SPEED LAPS SEED`: 1회 주행, 결과 한 줄을 `exp/results/CFG.txt` 에 추가
  - `sweep.sh CFG SPEED`: 장애물 5·3개 x 개발 seed(2026 7 42 4001 4002) x 10랩
  - 상수 바꾸기: 환경변수 `BMPCC_<상수명>=값` (obstacles.py 모듈 상수, 시작 시 로그에 출력). 개발용
- 목표: 장애물 1/3/5개, 10랩까지 장애물·벽 무충돌 (평가: 10랩 또는 3분 → 랩 18 s 이하면 됨)
- 방침: 강화학습 없음, 파라미터 최적화 먼저.

## 기록
| 설정 | 내용 | 결과 파일 |
|---|---|---|
| base_v8 | 원본 그대로, 최고 속도 8 m/s | `exp/results/base_v8.txt` |
| A_v6_obs35 | 최고 속도 6, 장애물 근처 상한 3.5 m/s | `exp/results/A_v6_obs35.txt` |
| B_v6_obs35_m12 | A + 장애물 옆 여유 0.06 → 0.12 m | `exp/results/B_v6_obs35_m12.txt` |
