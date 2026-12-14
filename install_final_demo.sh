#!/bin/bash
# install_final_demo.sh — 8조 최종 레이스 스택(Biased-MPPI)을 misys:forza_full 컨테이너에 설치한다.
#
# 하는 일
#   1) 소스 준비: 이 스크립트가 저장소 안에 있으면 그 저장소를, 아니면 GitHub 에서 /home/misys/2026-ADP-Project 로 받는다
#   2) 파일 설치 (바꾸기 전 파일은 /home/misys/forza_ws/backup_final_demo_<시각>/ 에 보관)
#      biased_mppi/            (8조 주행 노드 패키지)          -> race_stack/biased_mppi
#      race_stack_changes/     (수업 스택에서 고친 파일: 파티클 필터, GT 없는 오도메트리) -> race_stack/ 같은 경로에 덮어씀
#      final_setting/          (교수님 12/11 배포 공식 평가 설정: sim.yaml, race_manager) -> race_stack/ 같은 경로
#                              race_stack 원본(git HEAD)과 같을 때만 바꾼다. 이미 다른 버전이 있으면 그대로 두고 알린다
#      README.md               (제출 문서, 저장소 맨 위)        -> /home/misys/README.md
#      final_demo/             (실행 스크립트, 데모 영상, 발표 PDF) -> /home/misys/final_demo, /home/misys/final_demo.mp4, /home/misys/*.pdf
#      이 스크립트 사본, git log --stat                       -> /home/misys/install_final_demo.sh, git_commit_history.txt
#   3) colcon build (biased_mppi + 바뀐 패키지) 후 설치 확인
#   F1Tenth Gym 시뮬레이터와 race_manager 코드는 고치지 않는다 (공식 배포본을 그대로 넣기만 함).
#
# 사용 (컨테이너 안, root 또는 misys 모두 가능)
#   bash install_final_demo.sh                 # GitHub main 을 받아 설치 (저장소 밖에서 실행할 때)
#   REF=<커밋|브랜치|태그> bash install_final_demo.sh
#   bash /path/to/2026-ADP-Project/install_final_demo.sh   # 받아 둔 저장소로 설치
#
# [담당] 지민혁 작성 (함수 step, fail, run_user, backup_file 포함). 국소이: (b) 의 패키지 이름 처리 한 줄 (4e5aea6),
#        (d) 데모용 init_pf_pose.py 사본 경로 (9ee39ec)
set -eo pipefail

REPO_URL=${REPO_URL:-https://github.com/qazwsx1121/2026-ADP-Project.git}
REF=${REF:-main}
TARGET_USER=${TARGET_USER:-misys}
TARGET_HOME=$(getent passwd "$TARGET_USER" | cut -d: -f6)
[ -n "$TARGET_HOME" ] || { echo "[install] 사용자 $TARGET_USER 가 없습니다"; exit 1; }
FORZA_WS=${FORZA_WS:-$TARGET_HOME/forza_ws}
WS=$FORZA_WS/race_stack
DEMO_DST=$TARGET_HOME/final_demo
STAMP=$(date +%Y%m%d_%H%M%S)
BACKUP=$FORZA_WS/backup_final_demo_$STAMP

step() { echo; echo "==== [install] $* ===="; }
fail() { echo "[install] 실패: $*" >&2; exit 1; }

# root 로 실행해도 파일은 misys 소유로 만들고 빌드도 misys 로 한다
if [ "$(id -u)" = 0 ]; then
  AS_USER=(sudo -u "$TARGET_USER" -H)
else
  [ "$(id -un)" = "$TARGET_USER" ] || fail "root 또는 $TARGET_USER 로 실행하세요 (현재: $(id -un))"
  AS_USER=()
fi
run_user() { "${AS_USER[@]}" bash -c "$1"; }

[ -d "$WS/stack_master" ] || fail "race_stack 이 없습니다: $WS (misys:forza_full 컨테이너에서 실행하세요)"
[ -f /opt/ros/humble/setup.bash ] || fail "ROS 2 Humble 이 없습니다"

# ---------------------------------------------------------------- 1) source
step "1/3 소스 준비"
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# 받아 둔 저장소는 misys 소유일 때만 그대로 쓴다. root 가 받은 저장소(예: /root/2026-ADP-Project)는 misys 가 읽지 못하거나
# git 이 "dubious ownership" 으로 거부해서 (git_commit_history.txt 가 빠짐) GitHub 에서 misys 로 새로 받는다
if [ -f "$SCRIPT_DIR/biased_mppi/package.xml" ] && [ -d "$SCRIPT_DIR/final_setting" ] \
    && [ "$(stat -c %U "$SCRIPT_DIR")" = "$TARGET_USER" ]; then
  SRC=$SCRIPT_DIR
  echo "저장소 사용: $SRC ($(run_user "git -C '$SRC' log --oneline -1" 2>/dev/null || echo 'git 정보 없음'))"
else
  command -v git >/dev/null || { apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y git; }
  SRC=$TARGET_HOME/2026-ADP-Project
  if [ -d "$SRC/.git" ]; then
    # 평가 PC 처럼 네트워크가 없으면 받아 둔 저장소를 그대로 쓴다
    run_user "git -C '$SRC' fetch --all --tags" 2>/dev/null || echo "네트워크 없음: 받아 둔 $SRC 를 그대로 사용"
    run_user "git -C '$SRC' checkout -q '$REF' && (git -C '$SRC' pull -q --ff-only 2>/dev/null || true)"
  else
    run_user "git clone '$REPO_URL' '$SRC' && git -C '$SRC' checkout '$REF'"
  fi
  echo "GitHub 에서 받음: $SRC ($(run_user "git -C '$SRC' log --oneline -1"))"
fi
for f in biased_mppi/package.xml biased_mppi/src/biased_mppi_node.cpp final_demo/run_demo.sh final_demo/init_pf_pose.py; do
  [ -f "$SRC/$f" ] || fail "$f 가 소스에 없습니다"
done

# ---------------------------------------------------------------- 2) files
step "2/3 파일 설치 (이전 파일은 $BACKUP)"
run_user "mkdir -p '$BACKUP'"
CHANGED_PKGS=""
backup_file() {  # backup_file <race_stack 기준 경로>
  [ -f "$WS/$1" ] && run_user "mkdir -p '$BACKUP/race_stack/$(dirname "$1")' && cp '$WS/$1' '$BACKUP/race_stack/$1'" || true
}

# (a) 주행 노드 패키지
if [ -d "$WS/biased_mppi" ]; then run_user "mv '$WS/biased_mppi' '$BACKUP/biased_mppi'"; fi
run_user "cp -r '$SRC/biased_mppi' '$WS/biased_mppi'"
echo "biased_mppi -> $WS/biased_mppi"

# (b) 수업 스택에서 고친 파일 (파티클 필터, GT 없는 오도메트리: EKF 끄는 launch 인자, berlin_sim_launch, berlin_start, berlin_model_odom)
while IFS= read -r f; do
  rel=${f#$SRC/race_stack_changes/}
  backup_file "$rel"
  run_user "mkdir -p '$(dirname "$WS/$rel")' && cp '$f' '$WS/$rel'"
  echo "$rel -> $WS/$rel"
  # 아래 한 줄은 국소이 담당 (4e5aea6)
  case $rel in utilities/nodes/*) pkg=$(echo "$rel" | cut -d/ -f3) ;; *) pkg=${rel%%/*} ;; esac  # 예: frenet_odom_republisher
  CHANGED_PKGS="$CHANGED_PKGS $pkg"
done < <(find "$SRC/race_stack_changes" -type f ! -name "*.md" ! -name "*.diff" ! -path "*/__pycache__/*" | sort)

# (c) 공식 평가 설정 (교수님 배포본). race_stack 원본 그대로일 때만 바꾸고, 다른 버전이 이미 있으면 건드리지 않는다
while IFS= read -r f; do
  rel=${f#$SRC/final_setting/}
  dst="$WS/$rel"
  if [ -f "$dst" ] && cmp -s "$f" "$dst"; then
    echo "$rel: 이미 공식 배포본과 같음"
    continue
  fi
  if [ -f "$dst" ] && run_user "git -C '$WS' cat-file -e 'HEAD:$rel'" 2>/dev/null \
      && ! run_user "git -C '$WS' show 'HEAD:$rel'" 2>/dev/null | cmp -s - "$dst"; then
    echo "$rel: 원본도 배포본도 아닌 다른 버전이 있어 그대로 둠 (확인 필요: $dst)"
    continue
  fi
  backup_file "$rel"
  run_user "mkdir -p '$(dirname "$dst")' && cp '$f' '$dst'"
  echo "$rel -> $dst (공식 배포본)"
  case "$rel" in
    stack_master/*) CHANGED_PKGS="$CHANGED_PKGS stack_master" ;;
    utilities/nodes/race_manager/*) CHANGED_PKGS="$CHANGED_PKGS race_manager" ;;
  esac
done < <(find "$SRC/final_setting" -type f | sort)
CHANGED_PKGS=$(echo $CHANGED_PKGS | tr ' ' '\n' | sort -u | tr '\n' ' ')

# (d) 실행 스크립트와 제출 문서 (/home/misys 아래)
if [ -d "$DEMO_DST" ]; then run_user "mv '$DEMO_DST' '$BACKUP/final_demo'"; fi
run_user "mkdir -p '$DEMO_DST' && cp '$SRC/final_demo/run_demo.sh' '$SRC/final_demo/init_pf_pose.py' '$DEMO_DST/' && chmod +x '$DEMO_DST/run_demo.sh'"
echo "run_demo.sh, init_pf_pose.py -> $DEMO_DST/"
# 제출 문서: 저장소 맨 위의 README.md (12/14 전에는 final_demo/README.md)
README_SRC=$SRC/README.md
[ -f "$SRC/final_demo/README.md" ] && README_SRC=$SRC/final_demo/README.md
if [ -f "$README_SRC" ]; then
  [ -f "$TARGET_HOME/README.md" ] && run_user "cp '$TARGET_HOME/README.md' '$BACKUP/home_README.md'"
  run_user "cp '$README_SRC' '$TARGET_HOME/README.md'"
  echo "${README_SRC#$SRC/} -> $TARGET_HOME/README.md"
fi
if [ -f "$SRC/final_demo/final_demo.mp4" ]; then
  run_user "cp '$SRC/final_demo/final_demo.mp4' '$TARGET_HOME/final_demo.mp4'"
  echo "final_demo/final_demo.mp4 -> $TARGET_HOME/final_demo.mp4"
fi
# 제출물 5번: 최종 발표 PDF (final_demo/ 안의 .pdf 를 이름 그대로 /home/misys 로)
for pdf in "$SRC"/final_demo/*.pdf; do
  [ -f "$pdf" ] || continue
  run_user "cp \"$pdf\" '$TARGET_HOME/'"
  echo "final_demo/$(basename "$pdf") -> $TARGET_HOME/$(basename "$pdf")"
done
# 제출물: 이 설치 스크립트 사본, 커밋 기록 (git log --stat, .mailmap 으로 GitHub 계정 대신 팀원 이름 표시)
if ! [ "$SCRIPT_DIR/install_final_demo.sh" -ef "$TARGET_HOME/install_final_demo.sh" ]; then
  run_user "cp '$SRC/install_final_demo.sh' '$TARGET_HOME/install_final_demo.sh' && chmod +x '$TARGET_HOME/install_final_demo.sh'"
  echo "install_final_demo.sh -> $TARGET_HOME/install_final_demo.sh"
fi
if run_user "git -C '$SRC' rev-parse -q --verify HEAD" >/dev/null 2>&1; then
  run_user "git -C '$SRC' log --stat > '$TARGET_HOME/git_commit_history.txt'"
  echo "git log --stat -> $TARGET_HOME/git_commit_history.txt ($(run_user "git -C '$SRC' log --oneline -1"))"
else
  echo "주의: $SRC 의 git 기록을 읽지 못해 git_commit_history.txt 를 만들지 못했습니다"
fi

# ---------------------------------------------------------------- 3) build + check
step "3/3 빌드 (biased_mppi $CHANGED_PKGS)"
run_user "source /opt/ros/humble/setup.bash && { [ -f '$WS/install/setup.bash' ] && source '$WS/install/setup.bash' || true; } && \
  cd '$WS' && colcon build --packages-select biased_mppi $CHANGED_PKGS --cmake-args -DCMAKE_BUILD_TYPE=Release" \
  || fail "colcon build (위 메시지 확인)"

run_user "source /opt/ros/humble/setup.bash && source '$WS/install/setup.bash' && \
  test -x \"\$(ros2 pkg prefix biased_mppi)/lib/biased_mppi/biased_mppi_node\" && \
  test -f \"\$(ros2 pkg prefix biased_mppi)/share/biased_mppi/config/biased_mppi.yaml\" && \
  test -f \"\$(ros2 pkg prefix biased_mppi)/share/biased_mppi/launch/biased_mppi_launch.xml\"" \
  || fail "설치 확인 (biased_mppi_node / 설정 / launch 파일이 없음)"
run_user "source /opt/ros/humble/setup.bash && source '$WS/install/setup.bash' && \
  test -f \"\$(ros2 pkg prefix stack_master)/share/stack_master/launch/berlin_sim_launch.xml\" && \
  test -x \"\$(ros2 pkg prefix stack_master)/lib/stack_master/berlin_model_odom\" && \
  test -x \"\$(ros2 pkg prefix stack_master)/lib/stack_master/berlin_start\"" \
  || fail "설치 확인 (GT 없는 스택: berlin_sim_launch.xml / berlin_model_odom / berlin_start 가 없음)"
SIM_SHARE=$(run_user "source /opt/ros/humble/setup.bash && source '$WS/install/setup.bash' && ros2 pkg prefix stack_master")/share/stack_master/config/SIM/sim.yaml
cmp -s "$SRC/final_setting/stack_master/config/SIM/sim.yaml" "$SIM_SHARE" \
  && echo "출발 자세: 공식 sim.yaml 사용 중" || echo "주의: 설치된 sim.yaml 이 공식 배포본과 다릅니다 ($SIM_SHARE)"

echo
echo "==== [install] 완료 ===="
echo "실행 (컨테이너 터미널 하나에서):  bash $DEMO_DST/run_demo.sh <장애물 수 1|3|5> [seed]"
echo "자세한 사용법: $TARGET_HOME/README.md 의 [레이스 스택 사용법]"
echo "이전 파일: $BACKUP"
