#!/bin/bash
# install_final_demo.sh — 8조 SVG-MPPI(플래너) + Pure Pursuit(컨트롤러) 레이스 스택을 misys:forza_full 컨테이너에 설치한다.
#
# 하는 일
#   1) apt 패키지 설치: grid_map(core/ros/msgs), ackermann_msgs, yaml-cpp, eigen, scipy (이미 있으면 건너뜀)
#   2) 소스 준비: 이 스크립트가 저장소 안에 있으면 그 저장소를, 아니면 GitHub 에서 받는다
#   3) proj-svg_mppi(공식 SVG-MPPI 코드 + 8조 수정)      -> /home/misys/forza_ws/proj-svg_mppi
#      svg_mppi(ROS 2 노드 패키지)                       -> /home/misys/forza_ws/race_stack/svg_mppi
#      race_stack_changes/(수업 스택에서 고친 파일)      -> /home/misys/forza_ws/race_stack/ 같은 경로에 덮어씀
#      바꾸기 전 파일은 /home/misys/forza_ws/backup_final_demo_<시각>/ 에 보관
#   4) colcon build (svg_mppi + 고친 패키지) 후 설치 확인
#   F1Tenth Gym 시뮬레이터와 race_manager 는 건드리지 않는다.
#
# 사용 (컨테이너 안, root 또는 misys 모두 가능)
#   bash install_final_demo.sh                 # GitHub main 을 받아 설치 (저장소 밖에서 실행할 때)
#   REF=<커밋|브랜치|태그> bash install_final_demo.sh
#   bash /path/to/2026-ADP-Project/install_final_demo.sh   # 받아 둔 저장소로 설치
set -eo pipefail

REPO_URL=${REPO_URL:-https://github.com/qazwsx1121/2026-ADP-Project.git}
REF=${REF:-main}
TARGET_USER=${TARGET_USER:-misys}
TARGET_HOME=$(getent passwd "$TARGET_USER" | cut -d: -f6)
[ -n "$TARGET_HOME" ] || { echo "[install] 사용자 $TARGET_USER 가 없습니다"; exit 1; }
FORZA_WS=${FORZA_WS:-$TARGET_HOME/forza_ws}
WS=$FORZA_WS/race_stack
CORE_DST=$FORZA_WS/proj-svg_mppi
STAMP=$(date +%Y%m%d_%H%M%S)
BACKUP=$FORZA_WS/backup_final_demo_$STAMP

step() { echo; echo "==== [install] $* ===="; }
fail() { echo "[install] 실패: $*" >&2; exit 1; }

# root 로 실행해도 race_stack 파일은 misys 소유로 만들고 빌드도 misys 로 한다
if [ "$(id -u)" = 0 ]; then
  SUDO=""
  AS_USER=(sudo -u "$TARGET_USER" -H)
else
  [ "$(id -un)" = "$TARGET_USER" ] || fail "root 또는 $TARGET_USER 로 실행하세요 (현재: $(id -un))"
  SUDO="sudo"
  AS_USER=()
fi
run_user() { "${AS_USER[@]}" bash -c "$1"; }

[ -d "$WS" ] || fail "race_stack 이 없습니다: $WS (misys:forza_full 컨테이너에서 실행하세요)"
[ -f /opt/ros/humble/setup.bash ] || fail "ROS 2 Humble 이 없습니다"

# ---------------------------------------------------------------- 1) apt
step "1/4 apt 패키지"
PKGS=(ros-humble-grid-map-core ros-humble-grid-map-ros ros-humble-grid-map-msgs ros-humble-ackermann-msgs
      libyaml-cpp-dev libeigen3-dev python3-scipy git)
MISSING=()
for p in "${PKGS[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || MISSING+=("$p"); done
if [ ${#MISSING[@]} -gt 0 ]; then
  echo "설치: ${MISSING[*]}"
  $SUDO apt-get update
  DEBIAN_FRONTEND=noninteractive $SUDO apt-get install -y "${MISSING[@]}"
else
  echo "필요한 패키지가 모두 있습니다"
fi

# ---------------------------------------------------------------- 2) source
step "2/4 소스 준비"
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [ -d "$SCRIPT_DIR/svg_mppi" ] && [ -d "$SCRIPT_DIR/proj-svg_mppi/src/mppi_controller" ]; then
  SRC=$SCRIPT_DIR
  echo "저장소 사용: $SRC ($(git -C "$SRC" log --oneline -1 2>/dev/null || echo 'git 정보 없음'))"
else
  SRC=$TARGET_HOME/2026-ADP-Project
  if [ -d "$SRC/.git" ]; then
    run_user "git -C '$SRC' fetch --all --tags && git -C '$SRC' checkout '$REF' && (git -C '$SRC' pull --ff-only 2>/dev/null || true)"
  else
    run_user "git clone '$REPO_URL' '$SRC' && git -C '$SRC' checkout '$REF'"
  fi
  echo "GitHub 에서 받음: $SRC ($(git -C "$SRC" log --oneline -1))"
fi
[ -f "$SRC/proj-svg_mppi/src/mppi_controller/src/stein_variational_guided_mppi.cpp" ] || fail "proj-svg_mppi 가 소스에 없습니다"
[ -f "$SRC/svg_mppi/package.xml" ] || fail "svg_mppi 패키지가 소스에 없습니다"

# ---------------------------------------------------------------- 3) files
step "3/4 파일 설치 (이전 파일은 $BACKUP)"
run_user "mkdir -p '$BACKUP'"
# 공식 SVG-MPPI 코드 (8조 수정 포함). race_stack 밖에 두어 colcon 이 ROS 1 패키지로 빌드하려 하지 않게 한다
if [ -d "$CORE_DST" ]; then run_user "mv '$CORE_DST' '$BACKUP/proj-svg_mppi'"; fi
run_user "cp -r '$SRC/proj-svg_mppi' '$CORE_DST'"
echo "proj-svg_mppi -> $CORE_DST"
# ROS 2 노드 패키지
if [ -d "$WS/svg_mppi" ]; then run_user "mv '$WS/svg_mppi' '$BACKUP/svg_mppi'"; fi
run_user "cp -r '$SRC/svg_mppi' '$WS/svg_mppi'"
echo "svg_mppi -> $WS/svg_mppi"
# 수업 스택에서 고친 파일
CHANGED_PKGS=""
if [ -d "$SRC/race_stack_changes" ]; then
  while IFS= read -r f; do
    rel=${f#$SRC/race_stack_changes/}
    dst="$WS/$rel"
    if [ -f "$dst" ]; then run_user "mkdir -p '$BACKUP/race_stack/$(dirname "$rel")' && cp '$dst' '$BACKUP/race_stack/$rel'"; fi
    run_user "mkdir -p '$(dirname "$dst")' && cp '$f' '$dst'"
    echo "$rel -> $dst"
    CHANGED_PKGS="$CHANGED_PKGS ${rel%%/*}"
  done < <(find "$SRC/race_stack_changes" -type f ! -name "*.md" ! -name "*.diff")
  CHANGED_PKGS=$(echo $CHANGED_PKGS | tr ' ' '\n' | sort -u | tr '\n' ' ')
fi

# ---------------------------------------------------------------- 4) build + check
step "4/4 빌드 (svg_mppi $CHANGED_PKGS)"
run_user "source /opt/ros/humble/setup.bash && { [ -f '$WS/install/setup.bash' ] && source '$WS/install/setup.bash' || true; } && \
  cd '$WS' && colcon build --packages-select svg_mppi $CHANGED_PKGS \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DSVG_MPPI_CORE_DIR='$CORE_DST/src/mppi_controller'" \
  || fail "colcon build (위 메시지 확인)"

run_user "source /opt/ros/humble/setup.bash && source '$WS/install/setup.bash' && \
  test -x \"\$(ros2 pkg prefix svg_mppi)/lib/svg_mppi/svg_mppi_node\" && \
  test -f \"\$(ros2 pkg prefix svg_mppi)/share/svg_mppi/config/svg_mppi_light.yaml\" && \
  test -f \"\$(ros2 pkg prefix svg_mppi)/share/svg_mppi/launch/svg_mppi_launch.xml\"" \
  || fail "설치 확인 (svg_mppi_node / 설정 / launch 파일이 없음)"

echo
echo "==== [install] 완료 ===="
echo "새 터미널에서: source /opt/ros/humble/setup.bash && source $WS/install/setup.bash"
echo "  T1: ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf"
echo "  T2: ros2 launch svg_mppi svg_mppi_launch.xml"
echo "  T3: ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<seed> num_obstacles:=<1|3|5>"
echo "이전 파일: $BACKUP"
