cmake_minimum_required(VERSION 3.20)
project(rover_lidar)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(scan_upright_component SHARED cpp/scan_upright.cpp)
target_compile_features(scan_upright_component PRIVATE cxx_std_17)
ament_target_dependencies(scan_upright_component
  geometry_msgs rclcpp rclcpp_components rover_interfaces sensor_msgs tf2_ros)
rclcpp_components_register_node(scan_upright_component
  PLUGIN "rover_lidar::ScanUpright" EXECUTABLE scan_upright)
add_library(lidar_component SHARED cpp/lidar_node.cpp)
target_compile_features(lidar_component PRIVATE cxx_std_17)
target_link_libraries(lidar_component nlohmann_json::nlohmann_json)
ament_target_dependencies(lidar_component
  geometry_msgs rclcpp rclcpp_components rover_interfaces sensor_msgs std_msgs tf2_ros)
rclcpp_components_register_node(lidar_component
  PLUGIN "rover_lidar::LidarNode" EXECUTABLE lidar_node)
install(TARGETS scan_upright_component lidar_component LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  ament_add_pytest_test(lidar_reference test)
  add_executable(tyre_occlusion_test test/test_tyre_occlusion.cpp)
  target_compile_features(tyre_occlusion_test PRIVATE cxx_std_17)
  target_include_directories(tyre_occlusion_test PRIVATE cpp)
  ament_add_test(tyre_occlusion_cpp GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "$<TARGET_FILE:tyre_occlusion_test>")
  add_executable(scan_geometry_test test/test_scan_geometry_cpp.cpp)
  target_include_directories(scan_geometry_test PRIVATE cpp)
  ament_add_test(scan_geometry_cpp GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "$<TARGET_FILE:scan_geometry_test>")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(lidar_equivalence test/lidar_equivalence.cpp)
  target_compile_features(lidar_equivalence PRIVATE cxx_std_17)
  target_include_directories(lidar_equivalence PRIVATE cpp)
  ament_add_test(lidar_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_lidar_equivalence.py"
      "$<TARGET_FILE:lidar_equivalence>")
endif()

ament_package()
