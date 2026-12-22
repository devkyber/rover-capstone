cmake_minimum_required(VERSION 3.18)
project(rover_autonomy)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(rover_checked_smac_planner SHARED cpp/checked_smac_planner.cpp)
target_compile_features(rover_checked_smac_planner PRIVATE cxx_std_17)
target_link_libraries(rover_checked_smac_planner Eigen3::Eigen)
ament_target_dependencies(rover_checked_smac_planner
  geometry_msgs nav_msgs nav2_core nav2_costmap_2d nav2_msgs nav2_smac_planner pluginlib rclcpp tf2_ros)
pluginlib_export_plugin_description_file(nav2_core checked_smac_plugin.xml)
add_library(rover_goal_integrity_bt SHARED cpp/goal_integrity_bt.cpp)
target_compile_features(rover_goal_integrity_bt PRIVATE cxx_std_17)
target_compile_definitions(rover_goal_integrity_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(rover_goal_integrity_bt behaviortree_cpp_v3 geometry_msgs nav_msgs nav2_msgs rclcpp)
install(TARGETS rover_checked_smac_planner rover_goal_integrity_bt
  LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

set(defaults "${CMAKE_CURRENT_BINARY_DIR}/health_defaults.hpp")
add_custom_command(OUTPUT "${defaults}"
  COMMAND "${Python3_EXECUTABLE}" -m cpp.generate_health_defaults "${defaults}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  DEPENDS cpp/generate_health_defaults.py rover_autonomy/localization_health.py rover_autonomy/inverted_health.py
  VERBATIM)
add_custom_target(health_defaults DEPENDS "${defaults}")

add_executable(localization_health cpp/localization_health_node.cpp)
add_dependencies(localization_health health_defaults)
target_compile_features(localization_health PRIVATE cxx_std_17)
target_include_directories(localization_health PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(localization_health nlohmann_json::nlohmann_json)
ament_target_dependencies(localization_health
  geometry_msgs rclcpp rover_interfaces sensor_msgs std_msgs tf2_msgs tf2_ros)
install(TARGETS localization_health DESTINATION lib/${PROJECT_NAME})

set(recovery_defaults_header "${CMAKE_CURRENT_BINARY_DIR}/recovery_defaults.hpp")
add_custom_command(OUTPUT "${recovery_defaults_header}"
  COMMAND "${Python3_EXECUTABLE}" -m cpp.generate_recovery_defaults "${recovery_defaults_header}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  DEPENDS cpp/generate_recovery_defaults.py rover_autonomy/backup.py rover_autonomy/depth_pipeline.py
    rover_autonomy/escape.py rover_autonomy/floor_support.py rover_autonomy/mission_state.py rover_autonomy/moving_obstacles.py
    rover_autonomy/terrain.py
  VERBATIM)
add_custom_target(recovery_defaults DEPENDS "${recovery_defaults_header}")

add_library(recovery_selector STATIC cpp/recovery_node.cpp)
add_dependencies(recovery_selector recovery_defaults)
target_compile_features(recovery_selector PUBLIC cxx_std_17)
target_include_directories(recovery_selector PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(recovery_selector nlohmann_json::nlohmann_json)
ament_target_dependencies(recovery_selector
  geometry_msgs nav_msgs rclcpp rover_interfaces sensor_msgs std_msgs tf2_msgs tf2_ros)
foreach(selector escape backup_selector)
  add_executable(${selector} cpp/recovery_main.cpp)
  target_link_libraries(${selector} recovery_selector)
  install(TARGETS ${selector} DESTINATION lib/${PROJECT_NAME})
endforeach()
target_compile_definitions(backup_selector PRIVATE ROVER_BACKUP_SELECTOR)

set(depth_defaults "${CMAKE_CURRENT_BINARY_DIR}/depth_defaults.hpp")
add_custom_command(OUTPUT "${depth_defaults}"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/cpp/generate_depth_defaults.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/rover_autonomy/depth_filter.py" "${depth_defaults}"
  DEPENDS cpp/generate_depth_defaults.py config/depth.yaml rover_autonomy/depth_filter.py rover_autonomy/depth_obstacles.py
    ../rover_drive/config/rover.yaml ../rover_drive/rover_drive/controller.py
    ../rover_core/rover_core/swerve.py
  VERBATIM)
add_library(depth_core STATIC cpp/depth_backend.cpp cpp/depth_geometry.cpp cpp/depth_elevation.cpp
  cpp/depth_drops.cpp cpp/depth_memory.cpp cpp/depth_pipeline.cpp "${depth_defaults}")
target_compile_features(depth_core PUBLIC cxx_std_17)
target_include_directories(depth_core PUBLIC cpp "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(depth_core PUBLIC Eigen3::Eigen PRIVATE OpenMP::OpenMP_CXX)
# JetPack can install nvcc outside PATH. A host with no toolkit builds the
# same executable and uses its OpenMP backend.
if(NOT CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
  find_program(depth_nvcc nvcc HINTS /usr/local/cuda/bin /usr/local/cuda-12.6/bin)
  if(depth_nvcc)
    set(ENV{CUDACXX} "${depth_nvcc}")
    set(depth_cuda_environment TRUE)
  endif()
endif()
include(CheckLanguage)
check_language(CUDA)
if(depth_cuda_environment)
  unset(ENV{CUDACXX})
endif()
if(CMAKE_CUDA_COMPILER)
  enable_language(CUDA)
  set_target_properties(depth_core PROPERTIES CUDA_STANDARD 17 CUDA_STANDARD_REQUIRED ON
    CUDA_ARCHITECTURES 87)
  target_sources(depth_core PRIVATE cpp/depth_kernels.cu)
  target_compile_definitions(depth_core PRIVATE ROVER_DEPTH_CUDA)
  target_compile_options(depth_core PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(depth_core PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-ffp-contract=off>)
endif()
add_executable(depth_obstacles cpp/depth_node.cpp)
target_link_libraries(depth_obstacles PRIVATE depth_core nlohmann_json::nlohmann_json)
ament_target_dependencies(depth_obstacles PUBLIC builtin_interfaces geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2_ros rover_interfaces)
install(TARGETS depth_obstacles DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
function(install_python_node executable module)
  configure_file(scripts/node.in "${CMAKE_CURRENT_BINARY_DIR}/${executable}" @ONLY NEWLINE_STYLE UNIX
    FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)  # --symlink-install links to this file
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${executable}" DESTINATION lib/${PROJECT_NAME})
endfunction()
install_python_node(mission_node mission_node)
install_python_node(one_pilot one_node)
add_library(one_grid SHARED cpp/one_grid.cpp)
target_compile_features(one_grid PRIVATE cxx_std_17)
target_compile_options(one_grid PRIVATE -O3 -ffp-contract=off)
install(TARGETS one_grid LIBRARY DESTINATION lib)
install_python_node(depth_obstacles_reference depth_obstacles)
install_python_node(ess_stereo ess_node)
install_python_node(flip_localization flip_localization_node)
install_python_node(people people)
install_python_node(companion_nodes companion_nodes)
install(DIRECTORY config launch behavior_trees models DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  ament_add_pytest_test(autonomy_reference test TIMEOUT 900)
  # Rule 30: run the linked acceptance file and the original earlier S3
  # review tests in Humble, even when the queue only stages ros2_ws/src.
  foreach(suite acceptance astra15 astra17 astra21)
    set(s3_result "${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/s3_${suite}.xml")
    ament_add_test(s3_${suite}
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/qualification/run_s3_acceptance.py"
        "${suite}" --junit "${s3_result}"
      RESULT_FILE "${s3_result}" TIMEOUT 900)
  endforeach()
  add_executable(goal_integrity_humble test/goal_integrity_humble.cpp)
  target_compile_features(goal_integrity_humble PRIVATE cxx_std_17)
  target_include_directories(goal_integrity_humble PRIVATE cpp)
  target_link_libraries(goal_integrity_humble Eigen3::Eigen)
  ament_target_dependencies(goal_integrity_humble
    behaviortree_cpp_v3 geometry_msgs nav_msgs nav2_core nav2_costmap_2d nav2_msgs
    nav2_smac_planner pluginlib rclcpp)
  ament_add_test(goal_integrity_humble GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "$<TARGET_FILE:goal_integrity_humble>" "$<TARGET_FILE:rover_goal_integrity_bt>"
    TIMEOUT 60)
  add_executable(health_equivalence test/health_equivalence.cpp)
  add_dependencies(health_equivalence health_defaults)
  target_compile_features(health_equivalence PRIVATE cxx_std_17)
  target_include_directories(health_equivalence PRIVATE cpp "${CMAKE_CURRENT_BINARY_DIR}")
  ament_add_test(health_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_health_equivalence.py"
      "$<TARGET_FILE:health_equivalence>")
  add_executable(recovery_equivalence test/recovery_equivalence.cpp)
  add_dependencies(recovery_equivalence recovery_defaults)
  target_compile_features(recovery_equivalence PRIVATE cxx_std_17)
  target_include_directories(recovery_equivalence PRIVATE cpp "${CMAKE_CURRENT_BINARY_DIR}")
  ament_add_test(recovery_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_recovery_equivalence.py"
      "$<TARGET_FILE:recovery_equivalence>")
  ament_add_test(recovery_node_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_recovery_node_equivalence.py"
      "$<TARGET_FILE:escape>" "$<TARGET_FILE:backup_selector>"
    TIMEOUT 90)

  add_executable(depth_equivalence test/depth_equivalence.cpp)
  target_link_libraries(depth_equivalence PRIVATE depth_core nlohmann_json::nlohmann_json)
  ament_add_test(depth_cpp_equivalence GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_depth_equivalence.py"
      --cpp "$<TARGET_FILE:depth_equivalence>")
  include(test/depth_tests.cmake)
endif()

ament_package()
