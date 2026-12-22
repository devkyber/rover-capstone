cmake_minimum_required(VERSION 3.16)
project(rover_imu)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(imu_node cpp/imu_node.cpp)
target_compile_features(imu_node PRIVATE cxx_std_17)
target_link_libraries(imu_node nlohmann_json::nlohmann_json)
ament_target_dependencies(imu_node ament_index_cpp geometry_msgs rclcpp sensor_msgs std_msgs)
install(TARGETS imu_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
configure_file(scripts/mpu_check "${CMAKE_CURRENT_BINARY_DIR}/mpu_check" @ONLY NEWLINE_STYLE UNIX)
install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/mpu_check" DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_pytest_test(mpu_python test)
  add_executable(mpu_equivalence test/mpu_equivalence.cpp)
  target_compile_features(mpu_equivalence PRIVATE cxx_std_17)
  target_include_directories(mpu_equivalence PRIVATE cpp)
  ament_add_test(mpu_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_mpu_equivalence.py"
      "$<TARGET_FILE:mpu_equivalence>")
endif()

ament_package()
