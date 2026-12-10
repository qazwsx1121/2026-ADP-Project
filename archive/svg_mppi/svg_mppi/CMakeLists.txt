cmake_minimum_required(VERSION 3.13)
project(svg_mppi)

# ---------------------------------------------------------------------------
# 알고리즘 본체는 공식 저장소(kohonda/proj-svg_mppi)의 파일을 이 패키지에서 직접 컴파일한다.
# 저장소의 proj-svg_mppi/ 는 공식 코드(f4fb7b7)에 8조 수정 1건을 더한 사본이다:
#   조향 변화율 비용 common.q_steer_rate (2026-12-05, 기본 0 = 공식 동작과 같음)
#   수정 위치는 "[team 8" 주석으로 표시. apply_to_pc.sh 가 이 사본을 아래 경로로 복사해서 빌드한다.
# 공식 코드를 고치면(VS Code) 이 패키지를 다시 빌드하는 것만으로 반영된다.
#   찾는 순서: -DSVG_MPPI_CORE_DIR=<경로>  >  ~/shared_dir/proj-svg_mppi (개발 PC, apply_to_pc.sh)
#              >  <race_stack 의 상위 폴더>/proj-svg_mppi (install_final_demo.sh 가 설치하는 곳, 예: ~/forza_ws/proj-svg_mppi)
#   공식 저장소(kohonda)를 그대로 받으면 8조 수정이 빠져 빌드가 안 된다. 반드시 이 저장소의 proj-svg_mppi/ 를 쓸 것.
# ---------------------------------------------------------------------------
set(_svg_core_shared "$ENV{HOME}/shared_dir/proj-svg_mppi/src/mppi_controller")
get_filename_component(_svg_core_ws "${CMAKE_CURRENT_SOURCE_DIR}/../../proj-svg_mppi/src/mppi_controller" ABSOLUTE)
if(EXISTS "${_svg_core_shared}/src/stein_variational_guided_mppi.cpp")
  set(_svg_core_default "${_svg_core_shared}")
else()
  set(_svg_core_default "${_svg_core_ws}")
endif()
set(SVG_MPPI_CORE_DIR "${_svg_core_default}" CACHE PATH "proj-svg_mppi/src/mppi_controller directory (team 8 copy)")
if(NOT EXISTS "${SVG_MPPI_CORE_DIR}/src/stein_variational_guided_mppi.cpp")
  message(FATAL_ERROR
    "\n[svg_mppi] 공식 코드(8조 사본)를 찾을 수 없습니다: ${SVG_MPPI_CORE_DIR}\n"
    "  이 저장소(qazwsx1121/2026-ADP-Project)의 proj-svg_mppi/ 를 ${_svg_core_shared} 또는 ${_svg_core_ws} 에 두거나\n"
    "  --cmake-args -DSVG_MPPI_CORE_DIR=<proj-svg_mppi/src/mppi_controller 경로> 로 지정하세요\n")
endif()
message(STATUS "[svg_mppi] official core: ${SVG_MPPI_CORE_DIR}")

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-O3)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(f110_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

# --- official solver (unmodified sources) ---
add_library(svg_mppi_solver SHARED
  ${SVG_MPPI_CORE_DIR}/src/prior_samples_with_costs.cpp
  ${SVG_MPPI_CORE_DIR}/src/mpc_base.cpp
  ${SVG_MPPI_CORE_DIR}/src/forward_mppi.cpp
  ${SVG_MPPI_CORE_DIR}/src/reverse_mppi.cpp
  ${SVG_MPPI_CORE_DIR}/src/stein_variational_mpc.cpp
  ${SVG_MPPI_CORE_DIR}/src/stein_variational_guided_mppi.cpp
)
target_include_directories(svg_mppi_solver PUBLIC
  ${SVG_MPPI_CORE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)
ament_target_dependencies(svg_mppi_solver grid_map_core)
target_link_libraries(svg_mppi_solver OpenMP::OpenMP_CXX)

# --- ROS 2 node (wrapper for the ForzaETH race stack) ---
add_executable(svg_mppi_node src/svg_mppi_node.cpp)
target_include_directories(svg_mppi_node PRIVATE
  ${SVG_MPPI_CORE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)
ament_target_dependencies(svg_mppi_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs
  ackermann_msgs f110_msgs tf2 tf2_ros grid_map_core)
target_link_libraries(svg_mppi_node svg_mppi_solver OpenMP::OpenMP_CXX)

install(TARGETS svg_mppi_solver
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)
install(TARGETS svg_mppi_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
