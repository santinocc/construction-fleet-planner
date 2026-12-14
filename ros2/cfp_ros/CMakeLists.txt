cmake_minimum_required(VERSION 3.16)
project(cfp_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cfp_interfaces REQUIRED)

# The planning library lives at the top of the repo and knows nothing about
# ROS. This package compiles the same sources into a static library, so the
# ROS nodes are a thin layer over code that is tested without ROS.
get_filename_component(CFP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." REALPATH)
add_library(cfp_core STATIC
  ${CFP_ROOT}/src/grid.cpp
  ${CFP_ROOT}/src/site_loader.cpp
  ${CFP_ROOT}/src/astar.cpp
  ${CFP_ROOT}/src/constraints.cpp
  ${CFP_ROOT}/src/space_time_astar.cpp
  ${CFP_ROOT}/src/conflicts.cpp
  ${CFP_ROOT}/src/cbs.cpp
  ${CFP_ROOT}/src/prioritized.cpp
)
target_include_directories(cfp_core PUBLIC ${CFP_ROOT}/include)
set_target_properties(cfp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node cfp_core rclcpp::rclcpp ${nav_msgs_TARGETS} ${std_srvs_TARGETS}
  ${cfp_interfaces_TARGETS})

add_executable(fleet_sim_node src/fleet_sim_node.cpp)
target_link_libraries(fleet_sim_node rclcpp::rclcpp ${geometry_msgs_TARGETS} ${visualization_msgs_TARGETS}
  tf2_ros::tf2_ros ${cfp_interfaces_TARGETS})

foreach(t planner_node fleet_sim_node)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

install(TARGETS planner_node fleet_sim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
# The site maps from the repo, so the launch file can find them by package.
install(DIRECTORY ${CFP_ROOT}/maps/ DESTINATION share/${PROJECT_NAME}/maps)

ament_package()
