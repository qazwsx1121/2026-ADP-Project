> **[12/10 보관]** 저장소 정리 때 `members/`를 `archive/members/`로 옮겼습니다. 아래 본문과 하위 README의 경로(`members/...`)는 옮기기 전 기준이므로 앞에 `archive/`를 붙여 읽으면 됩니다.
> MPCC(`berlin_mpcc`)는 후보가 되어 저장소 루트 `berlin_mpcc/`로 옮겼습니다.

# 팀원별 조사 작업

팀원이 SVG-MPPI 말고 다른 플래너·컨트롤러를 조사하거나 따로 실험한 결과를 모아 두는 폴더입니다.
**[12/10] 주행 코드 후보는 저장소 루트의 `biased_mppi/`, `berlin_mpcc/`입니다** (예전 SVG-MPPI는 `archive/svg_mppi/`). 이 폴더의 코드는 `apply_to_pc.sh`가 복사하지 않고 빌드되지도 않으므로, 주행에는 영향이 없습니다.

## 정리 규칙

- 위치: `members/<GitHub 아이디(소문자)>/<주제>/`
- 각 주제 폴더에 `README.md`를 두고 무엇을 조사했는지, 실행 방법, 결과(랩타임, 충돌 등)를 적습니다.
- 새 작업은 새 브랜치에서 **자기 폴더 안에만** 파일을 추가하고 PR을 올립니다. 다른 폴더(특히 `biased_mppi/`, `berlin_mpcc/`)는 수정하지 않습니다. 그러면 다른 사람 작업과 충돌이 나지 않습니다.
- PR은 **Create a merge commit**으로 머지합니다(작성자의 커밋이 main 히스토리에 그대로 남음).
- 작업을 다 넣은 뒤 아래 표에 한 줄을 추가합니다.

## 작업 목록

| 팀원 | 주제 | 내용 | 결과 | 주행 코드 반영 | PR |
|---|---|---|---|---|---|
| Daldami | [`graph_planner`](daldami/graph_planner/) | Berlin용 그래프 기반 플래너 기준선 (경로 선택, 조향·속도 계산, `/drive` 발행) | 장애물 5개, 속도 상한 7.0 m/s, 180초 무충돌 8랩, 평균 19.015 s, 최고 17.880 s (학교 PC) | 사용 안 함 (비교용) | #22 |
| Daldami | [`pose_clock_fix`](daldami/pose_clock_fix/) | 시스템 시계 점프 시 차량 위치 외삽 오류 수정 (SVG-MPPI 노드 기준) | 시계 점프 재현 테스트에서 외삽 시간 400 ms → 18.54 ms | 사용 안 함 (작업 기록 보관) | #17 |
| byeongdsu | [`berlin_mpcc`](../../berlin_mpcc/) | Berlin용 MPCC(경로+제어 통합 최적화, CasADi/IPOPT) + LiDAR 장애물 회피, GT 미사용 | 장애물 1개 12 m/s: 시드 3개 10랩 무충돌, 최고 6.84 s / 장애물 3개 8 m/s: 시드 3개 10랩 무충돌, 최고 8.35 s / 장애물 5개는 아직 충돌 | 후보 (12/10 루트 `berlin_mpcc/`로 이동) | #25 |
| byeongdsu | [`berlin_mppi`](byeongdsu/berlin_mppi/) | (1단계) PF + CUDA MPPI(MPPI-Generic) + Pure Pursuit, GT 교사 파라미터 탐색 | 장애물 1/3/5개 시드 3개: 대부분 9~10랩, 최고 15.33~17.22 s → 속도 한계 | 사용 안 함 (중간 결과물) | |
| byeongdsu | [`berlin_rl`](byeongdsu/berlin_rl/) | (2단계) MPPI 속도 한계 보완 시도: End-to-End SAC (LiDAR CNN → 조향·속도) | 장애물 0개 단계까지만 학습, 최대 2랩, 최고 22.51 s → 중단 | 사용 안 함 (중간 결과물) | |
| byeongdsu | [`berlin_residual`](byeongdsu/berlin_residual/) | (3단계) MPPI+PP 위 기준 속도 보정 Residual SAC | 장애물 1/3/5개 최고 15.16 / 15.61 / 16.00 s (보정 0 대비 0.3~1.1 s 개선) → MPCC로 전환 | 사용 안 함 (중간 결과물) | |
