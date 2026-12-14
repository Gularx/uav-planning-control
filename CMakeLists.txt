cmake_minimum_required(VERSION 3.16)
project(uav_planning_control VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

# Core planning & control library (zero external dependencies, portable to SBC / MCU)
add_library(uav_pc
  src/dynamics/quadrotor_model.cpp
  src/estimation/target_ekf.cpp
  src/mapping/voxel_grid.cpp
  src/planning/astar_3d.cpp
  src/planning/min_snap_traj.cpp
  src/planning/terminal_guidance.cpp
  src/planning/swarm_coordinator.cpp
  src/control/se3_dfbc_controller.cpp
  src/control/indi_rate_controller.cpp
  src/mission/rmuc2027_fsm.cpp
)

target_include_directories(uav_pc
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# RMUC 2027 full-mission & 4-UAV swarm simulation binary
add_executable(sim_rmuc2027_mission
  apps/sim_rmuc2027_mission.cpp
)
target_link_libraries(sim_rmuc2027_mission PRIVATE uav_pc)

# Unit tests
enable_testing()
add_executable(test_uav_pc
  tests/test_uav_pc.cpp
)
target_link_libraries(test_uav_pc PRIVATE uav_pc)
add_test(NAME uav_pc_unit_tests COMMAND test_uav_pc)
