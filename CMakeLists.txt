cmake_minimum_required(VERSION 3.16)
project(construction_fleet_planner VERSION 0.1.0 LANGUAGES CXX)

# C++17: the default standard for ROS 2 (Humble/Jazzy), so the same
# library can be linked into ROS 2 nodes later without changes.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(CFP_BUILD_TESTS "Build unit tests" ON)

# ---- Core library: no ROS, no I/O beyond the site loader ----
add_library(cfp_core
  src/grid.cpp
  src/site_loader.cpp
  src/astar.cpp
  src/constraints.cpp
  src/space_time_astar.cpp
  src/conflicts.cpp
  src/cbs.cpp
  src/prioritized.cpp
)
target_include_directories(cfp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_options(cfp_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

# ---- Command-line tools ----
add_executable(cfp_plan apps/cfp_plan.cpp)
target_link_libraries(cfp_plan PRIVATE cfp_core)
target_compile_options(cfp_plan PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

# ---- Benchmark: success rate and planning time vs. robot count (step 5) ----
add_executable(cfp_bench apps/cfp_bench.cpp)
target_link_libraries(cfp_bench PRIVATE cfp_core)
target_compile_options(cfp_bench PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

# ---- Tests ----
if(CFP_BUILD_TESTS)
  enable_testing()
  # Prefer a system GoogleTest (apt: libgtest-dev, brew: googletest);
  # fall back to downloading it if none is installed.
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
    add_library(GTest::gtest_main ALIAS gtest_main)
  endif()
  include(GoogleTest)

  # Grid + site loader tests: should pass from step 1 on.
  add_executable(cfp_tests_core tests/test_grid.cpp tests/test_site_loader.cpp)
  target_link_libraries(cfp_tests_core PRIVATE cfp_core GTest::gtest_main)
  target_compile_definitions(cfp_tests_core PRIVATE CFP_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")
  gtest_discover_tests(cfp_tests_core)

  # A* tests: fail until A* is implemented (step 2).
  add_executable(cfp_tests_astar tests/test_astar.cpp)
  target_link_libraries(cfp_tests_astar PRIVATE cfp_core GTest::gtest_main)
  gtest_discover_tests(cfp_tests_astar)

  # Space-time A* and constraints (step 3).
  add_executable(cfp_tests_space_time tests/test_space_time_astar.cpp)
  target_link_libraries(cfp_tests_space_time PRIVATE cfp_core GTest::gtest_main)
  gtest_discover_tests(cfp_tests_space_time)

  # Conflict detection and CBS (step 4).
  add_executable(cfp_tests_cbs tests/test_cbs.cpp)
  target_link_libraries(cfp_tests_cbs PRIVATE cfp_core GTest::gtest_main)
  target_compile_definitions(cfp_tests_cbs PRIVATE CFP_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")
  gtest_discover_tests(cfp_tests_cbs)

  # Prioritized planning baseline and "blocked from" constraints (step 5).
  add_executable(cfp_tests_prioritized tests/test_prioritized.cpp)
  target_link_libraries(cfp_tests_prioritized PRIVATE cfp_core GTest::gtest_main)
  gtest_discover_tests(cfp_tests_prioritized)
endif()
