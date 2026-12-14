cmake_minimum_required(VERSION 3.16)
project(cfp_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Generates C++ and Python types for the messages (rosidl).
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotPlan.msg"
  "msg/FleetPlan.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
