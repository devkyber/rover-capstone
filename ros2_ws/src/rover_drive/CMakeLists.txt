cmake_minimum_required(VERSION 3.20)
project(rover_drive)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rclcpp REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

add_library(drive_core STATIC cpp/drive.cpp cpp/swerve.cpp cpp/sim_bus.cpp)
target_compile_features(drive_core PUBLIC cxx_std_17)
target_include_directories(drive_core PUBLIC cpp)
# A fused multiply-add can move a heading tie at a quantized steering boundary.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(drive_core PRIVATE -ffp-contract=off)
endif()

add_executable(drive_node_cpp cpp/drive_node.cpp cpp/dxl_bus.cpp)
target_link_libraries(drive_node_cpp drive_core nlohmann_json::nlohmann_json)
ament_target_dependencies(drive_node_cpp geometry_msgs rclcpp rover_interfaces std_msgs)
install(TARGETS drive_node_cpp DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
# Preserve the console commands from setup.py in the mixed C++/Python package.
foreach(entry IN ITEMS drive_node station_link dxl_check dxl_direction_test pico_battery
    video_link run_recorder clip_recorder mark_event)
  configure_file(cpp/python_entry.in ${CMAKE_CURRENT_BINARY_DIR}/entry_points/${entry} @ONLY)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/entry_points/${entry} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  ament_add_pytest_test(drive_reference test)
  add_executable(drive_equivalence test/drive_equivalence.cpp)
  target_link_libraries(drive_equivalence drive_core nlohmann_json::nlohmann_json)
  ament_add_test(drive_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_drive_equivalence.py"
      "$<TARGET_FILE:drive_equivalence>")
  ament_add_test(drive_steer_status GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_steer_command_status.py"
      "$<TARGET_FILE:drive_equivalence>")
  ament_add_test(drive_face_orderings GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 600
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_face_orderings.py"
      "$<TARGET_FILE:drive_equivalence>")
  ament_add_test(drive_face_replay GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 120
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_face_replay.py"
      "$<TARGET_FILE:drive_equivalence>")
  foreach(review IN ITEMS acceptance 15 16 19 22)
    ament_add_test(drive_astra_${review} GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 600
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_astra.py"
        "${review}" "$<TARGET_FILE:drive_equivalence>")
  endforeach()
  ament_add_test(drive_astra_25 GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 120
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_astra25.py"
      "$<TARGET_FILE:drive_equivalence>")
  find_package(Threads REQUIRED)
  add_executable(dxl_bus_test test/test_dxl_bus_linux.cpp cpp/dxl_bus.cpp)
  target_link_libraries(dxl_bus_test drive_core Threads::Threads)
  ament_add_test(drive_dxl_pty GENERATE_RESULT_FOR_RETURN_CODE_ZERO COMMAND "$<TARGET_FILE:dxl_bus_test>")
endif()

ament_package()
