#!/bin/bash
# 저장소 내용을 이 PC(수업 컨테이너)에 적용한다. 처음 설치와 업데이트 모두 이 스크립트 하나로.
# [담당] 이 스크립트는 지민혁 담당, 2)~3) biased_mppi 교체 부분(SVG-MPPI 제거)과 빌드 대상 biased_mppi 는 국소이 담당
#
#   1) ~/shared_dir/exp_tools 의 코드 폴더(tools, configs, analysis, report, pylib)와 안내서를 저장소 것으로 갱신
#      -> runs/, tuning/ 같은 실험·학습 결과는 건드리지 않음
#   2) (12/10 삭제) SVG-MPPI 공식 코드 — 더 이상 쓰지 않음
#   3) ~/forza_ws/race_stack/biased_mppi 를 저장소 것으로 교체 (기존 것은 백업) 후 빌드. 예전 svg_mppi 폴더는 백업으로 옮김
#   4) race_stack_changes/ 의 파일(수업 스택에서 우리가 고친 파일, 예: particle_filter)을 race_stack 에 덮어쓰고 그 패키지 빌드
#
# 사용 (컨테이너 터미널, misys@):
#   처음:     cd ~/shared_dir && git clone https://github.com/qazwsx1121/2026-ADP-Project.git
#   업데이트: cd ~/shared_dir/2026-ADP-Project && git pull
#   적용:     bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh            (빌드까지)
#             bash ~/shared_dir/2026-ADP-Project/apply_to_pc.sh --no-build (파일만)
# 경로를 바꾸려면: SHARED=<shared_dir 경로> WS=<race_stack 경로> bash apply_to_pc.sh
set -e
REPO=$(cd "$(dirname "$0")" && pwd)
SHARED=${SHARED:-$HOME/shared_dir}
WS=${WS:-$HOME/forza_ws/race_stack}
BUILD=1; [ "$1" = "--no-build" ] && BUILD=0
STAMP=$(date +%Y%m%d_%H%M%S)

echo "저장소: $REPO ($(git -C "$REPO" log --oneline -1 2>/dev/null || echo 'git 정보 없음'))"
echo "적용 대상: $SHARED, $WS"

# 0) 학습·실험 중이면 중단: 실행 중인 bash 스크립트 파일을 덮어쓰면 그 실행이 깨진다
if ps -eo args | grep -qE "[t]rain\.sh|[r]un_exp\.sh|[n]oise_sweep\.sh|[v]alidate\.sh|[b]atch2?\.sh"; then
  echo "학습이나 실험이 돌고 있습니다. 끝난 뒤에 다시 실행하세요:"
  ps -eo args | grep -E "[t]rain\.sh|[r]un_exp\.sh|[n]oise_sweep\.sh|[v]alidate\.sh|[b]atch2?\.sh" | head -3
  exit 1
fi
[ -d "$WS/src" ] || [ -d "$WS/stack_master" ] || { echo "race_stack 을 찾을 수 없습니다: $WS"; exit 1; }

same() { [ "$(realpath -m "$1")" = "$(realpath -m "$2")" ]; }
# [12/10] svg_mppi_exp -> exp_tools 이름 변경: 예전 폴더의 race_stack 원본 백업이 있으면 새 폴더로 가져옴
if [ -d "$SHARED/svg_mppi_exp/backup/race_stack_orig" ] && [ ! -d "$SHARED/exp_tools/backup/race_stack_orig" ]; then
  mkdir -p "$SHARED/exp_tools/backup" && cp -r "$SHARED/svg_mppi_exp/backup/race_stack_orig" "$SHARED/exp_tools/backup/"
  echo "      예전 백업 $SHARED/svg_mppi_exp/backup/race_stack_orig -> $SHARED/exp_tools/backup/"
fi

# 실행 권한(chmod +x) 변경을 git 이 "수정됨"으로 보지 않게: 안 그러면 다음 git pull 이 막힐 수 있다
git -C "$REPO" rev-parse --git-dir >/dev/null 2>&1 && git -C "$REPO" config core.fileMode false

# 1) exp_tools: 코드 폴더만 (결과 폴더 runs/ tuning/ 등은 그대로)
mkdir -p "$SHARED"
if same "$REPO/exp_tools" "$SHARED/exp_tools"; then
  echo "[1/4] exp_tools 는 저장소 폴더 그대로 사용 (링크) — 복사 생략"
else
  mkdir -p "$SHARED/exp_tools"
  for d in tools configs analysis report pylib; do
    [ -d "$REPO/exp_tools/$d" ] || continue
    mkdir -p "$SHARED/exp_tools/$d"
    cp -r "$REPO/exp_tools/$d/." "$SHARED/exp_tools/$d/"
  done
  cp "$REPO"/exp_tools/*.md "$SHARED/exp_tools/" 2>/dev/null || true
  echo "[1/4] $SHARED/exp_tools 의 tools/configs/analysis/report/pylib 갱신 (runs, tuning 은 그대로)"
fi
chmod +x "$SHARED"/exp_tools/tools/*.sh 2>/dev/null || true

# 2)~3) [12/10, 국소이 담당] SVG-MPPI 제거: race_stack 의 svg_mppi 는 백업으로 옮기고, biased_mppi 를 저장소 것으로 교체 + 빌드
if [ -d "$WS/svg_mppi" ] && ! same "$REPO/svg_mppi" "$WS/svg_mppi"; then
  mkdir -p "$SHARED/exp_tools/backup"
  mv "$WS/svg_mppi" "$SHARED/exp_tools/backup/race_stack_svg_mppi_$STAMP"
  echo "      기존 $WS/svg_mppi -> $SHARED/exp_tools/backup/race_stack_svg_mppi_$STAMP (더 이상 쓰지 않음)"
fi
if same "$REPO/biased_mppi" "$WS/biased_mppi"; then
  echo "[3/4] biased_mppi 는 저장소 폴더 그대로 사용 — 복사 생략"
else
  if [ -d "$WS/biased_mppi" ]; then
    mkdir -p "$SHARED/exp_tools/backup"
    mv "$WS/biased_mppi" "$SHARED/exp_tools/backup/race_stack_biased_mppi_$STAMP"
  fi
  cp -r "$REPO/biased_mppi" "$WS/biased_mppi"
  echo "[3/4] $WS/biased_mppi 교체"
fi

# 4) 수업 스택에서 고친 파일 (원본은 backup/ 에 보관)
CHANGED_PKGS=""
if [ -d "$REPO/race_stack_changes" ]; then
  while IFS= read -r f; do
    rel=${f#$REPO/race_stack_changes/}
    dst="$WS/$rel"
    if [ -f "$dst" ] && ! cmp -s "$f" "$dst"; then
      mkdir -p "$SHARED/exp_tools/backup/race_stack_orig/$(dirname "$rel")"
      [ -f "$SHARED/exp_tools/backup/race_stack_orig/$rel" ] || cp "$dst" "$SHARED/exp_tools/backup/race_stack_orig/$rel"
    fi
    mkdir -p "$(dirname "$dst")"; cp "$f" "$dst"
    case $rel in utilities/nodes/*) pkg=$(echo "$rel" | cut -d/ -f3) ;; *) pkg=${rel%%/*} ;; esac  # 예: frenet_odom_republisher
    CHANGED_PKGS="$CHANGED_PKGS $pkg"
  done < <(find "$REPO/race_stack_changes" -type f ! -name "*.md" ! -name "*.diff")
  CHANGED_PKGS=$(echo $CHANGED_PKGS | tr ' ' '\n' | sort -u | tr '\n' ' ')
  echo "[4/4] race_stack 에 반영: $CHANGED_PKGS (원본은 $SHARED/exp_tools/backup/race_stack_orig/)"
fi

if [ $BUILD = 1 ]; then
  set +e
  source /opt/ros/humble/setup.bash
  [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
  cd "$WS" && colcon build --packages-select biased_mppi 2>&1 | tail -3
  [ ${PIPESTATUS[0]} -eq 0 ] || { echo "빌드 실패: 위 메시지를 확인하세요"; exit 1; }
  if [ -n "$CHANGED_PKGS" ]; then
    cd "$WS" && colcon build --packages-select $CHANGED_PKGS 2>&1 | tail -2
    [ ${PIPESTATUS[0]} -eq 0 ] || { echo "빌드 실패 ($CHANGED_PKGS)"; exit 1; }
  fi
  echo "빌드 완료. 새 터미널에서: source ~/forza_ws/race_stack/install/setup.bash"
fi
echo "적용 끝."
