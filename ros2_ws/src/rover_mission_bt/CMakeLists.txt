cmake_minimum_required(VERSION 3.16)
project(rover_mission_bt LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

add_library(rover_mission_bt SHARED src/mission_tree.cpp)
target_compile_features(rover_mission_bt PRIVATE cxx_std_17)
ament_target_dependencies(rover_mission_bt behaviortree_cpp_v3)
set_target_properties(rover_mission_bt PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
install(TARGETS rover_mission_bt LIBRARY DESTINATION lib RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib)
ament_package()
