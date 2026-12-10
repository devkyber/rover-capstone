cmake_minimum_required(VERSION 3.8)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlipState.msg"
  "msg/WheelState.msg"
  "msg/WheelStates.msg"
  "msg/Observation.msg"
  "msg/TerrainAssessment.msg"
  "msg/Decision.msg"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)

ament_package()
