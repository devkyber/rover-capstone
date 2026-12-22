cmake_minimum_required(VERSION 3.8)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlipState.msg"
  "msg/FaceCorrection.msg"
  "msg/WheelState.msg"
  "msg/WheelStates.msg"
  "msg/Observation.msg"
  "msg/TerrainAssessment.msg"
  "msg/Decision.msg"
  "msg/MovingPerson.msg"
  "msg/MovingPersonArray.msg"
  "msg/PeopleCriticStats.msg"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})
ament_package()
