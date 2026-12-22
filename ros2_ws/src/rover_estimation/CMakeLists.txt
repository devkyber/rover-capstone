cmake_minimum_required(VERSION 3.16)
project(rover_estimation)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

set(defaults "${CMAKE_CURRENT_BINARY_DIR}/estimator_defaults.hpp")
add_custom_command(OUTPUT "${defaults}"
  COMMAND "${Python3_EXECUTABLE}" -m cpp.generate_defaults "${defaults}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  DEPENDS cpp/generate_defaults.py rover_estimation/estimator.py rover_estimation/eskf.py
    rover_estimation/imu_calibration.py rover_estimation/lidar_odometry.py ../rover_core/rover_core/flip.py
  VERBATIM)
add_library(estimator_core STATIC cpp/eskf.cpp cpp/estimator.cpp cpp/lidar_odometry.cpp "${defaults}")
set_target_properties(estimator_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(estimator_core PUBLIC cxx_std_17)
target_include_directories(estimator_core PUBLIC cpp "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(estimator_core PUBLIC Eigen3::Eigen)

add_library(estimator_component SHARED cpp/estimator_node.cpp cpp/imu_calibration.cpp)
target_link_libraries(estimator_component PRIVATE estimator_core nlohmann_json::nlohmann_json yaml-cpp)
ament_target_dependencies(estimator_component PUBLIC
  ament_index_cpp geometry_msgs nav_msgs rclcpp rclcpp_components rover_interfaces sensor_msgs
  std_msgs tf2_ros)
rclcpp_components_register_node(estimator_component
  PLUGIN "rover_estimation::EstimatorNode" EXECUTABLE estimator_node)
install(TARGETS estimator_component LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  ament_add_pytest_test(estimation_reference test)
  add_executable(estimator_equivalence test/estimator_equivalence.cpp)
  target_link_libraries(estimator_equivalence PRIVATE estimator_core)
  ament_add_test(estimator_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_cpp_equivalence.py"
      --cpp "$<TARGET_FILE:estimator_equivalence>")
  # Cross-layer producer test belongs above Layer 0. The sibling fixture is
  # built with the existing rover_drive dependency in the colcon workspace.
  ament_add_test(estimator_face_sources GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 180
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_face_sources.py"
      "${CMAKE_CURRENT_BINARY_DIR}/../rover_drive/drive_equivalence")
endif()

ament_package()
