cmake_minimum_required(VERSION 3.18)
project(berlin_mppi LANGUAGES CXX CUDA)

add_subdirectory(../MPPI-Generic mppi_generic EXCLUDE_FROM_ALL)
add_executable(berlin_mppi_smoke smoke.cu)
target_link_libraries(berlin_mppi_smoke PRIVATE MPPI::MPPI)

add_library(berlin_mppi_solver SHARED solver.cu)
target_link_libraries(berlin_mppi_solver PRIVATE MPPI::MPPI)
