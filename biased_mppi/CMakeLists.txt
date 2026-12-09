cmake_minimum_required(VERSION 3.13)
project(biased_mppi)

# Biased-MPPI (Trevisan & Alonso-Mora, RA-L 2024), C++ port of tud-amr/mppi_torch (simple mode + priors).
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
find_package(OpenMP REQUIRED)

add_executable(biased_mppi_node src/biased_mppi_node.cpp)
ament_target_dependencies(biased_mppi_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs ackermann_msgs f110_msgs tf2 tf2_ros)
target_link_libraries(biased_mppi_node OpenMP::OpenMP_CXX)

install(TARGETS biased_mppi_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
