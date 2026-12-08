cmake_minimum_required(VERSION 3.18)
project(berlin_mppi_followup LANGUAGES CXX CUDA)

set(MPPI_GENERIC_ROOT "" CACHE PATH "Path to the initialized MPPI-Generic checkout")
add_subdirectory("${MPPI_GENERIC_ROOT}" mppi_generic EXCLUDE_FROM_ALL)

add_library(berlin_mppi_solver SHARED solver.cu)
target_link_libraries(berlin_mppi_solver PRIVATE MPPI::MPPI)
