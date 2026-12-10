# 2026-ADP-Project (8조, Berlin)

## 12/10 회의 결정
- 지금까지 쓰던 SVG-MPPI는 쓰지 않습니다. 예전 시도와 결과는 [`archive/svg_mppi/`](archive/svg_mppi/)에 기록으로 남겼습니다.
- 후보 2개를 팀원 2명씩 맡아 시뮬레이션으로 검증하고 고칩니다. 최종 평가에는 둘 중 하나만 씁니다 (플래너 1개 + 컨트롤러 1개 규칙).

## 저장소 구성
| 경로 | 내용 |
|---|---|
| [`biased_mppi/`](biased_mppi/) | 후보 1: Biased-MPPI ROS 2 패키지 (PR #24). 설명: [`biased_mppi/README.md`](biased_mppi/README.md), 실험 기록: [`svg_mppi_exp/results/1210_biased/`](svg_mppi_exp/results/1210_biased/) |
| [`berlin_mpcc/`](berlin_mpcc/) | 후보 2: Berlin MPCC 주행 노드 (PR #25, `members/byeongdsu/`에서 옮김). 설치·실행·결과: [`berlin_mpcc/README.md`](berlin_mpcc/README.md) |
| [`svg_mppi_exp/`](svg_mppi_exp/) | 실험 도구 (`tools/run_exp.sh` 등)와 결과 기록. 이름은 예전 그대로지만 Biased-MPPI 실험도 이 도구로 돌립니다 |
| [`race_stack_changes/`](race_stack_changes/) | 수업 race_stack에서 우리가 고친 파일 (파티클 필터) |
| [`apply_to_pc.sh`](apply_to_pc.sh) | 컨테이너에 Biased-MPPI를 설치하고 빌드합니다. 컨테이너에 있던 `svg_mppi` 패키지는 백업 폴더로 옮겨집니다 |
| [`members/`](members/) | 팀원별 조사 작업 |
| [`archive/svg_mppi/`](archive/svg_mppi/) | 예전 SVG-MPPI 패키지, 공식 코드 수정본, 문서, 학교 PC 안내서 |

## 두 후보를 같이 다룰 때 주의
- 두 후보는 저장소 루트에 같은 높이로 나뉘어 있어서 (`biased_mppi/`, `berlin_mpcc/`) git 충돌은 없습니다. 각자 자기 후보 폴더만 고칩니다.
- race_stack 수정은 서로 다릅니다.
  - Biased-MPPI는 `race_stack_changes/`의 파티클 필터를 씁니다 (`apply_to_pc.sh`가 적용).
  - MPCC는 `berlin_mpcc/race_stack/race_stack.diff`를 씁니다 (EKF 끄기, 파티클 필터 수정 포함).
  - 두 파티클 필터 수정은 내용이 다르므로 한 컨테이너에 둘 다 적용할 때는 먼저 확인해야 합니다.
- 최종 제출물(`install_final_demo.sh`, 루트 README 평가 항목)은 최종 후보를 고른 뒤 새로 씁니다. 예전 SVG-MPPI용 설치 스크립트는 `archive/svg_mppi/install_final_demo.sh`에 있습니다.
