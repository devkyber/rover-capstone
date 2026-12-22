# Keep independent S4 tests away from the mission/goal-integrity test entries.
# Humble launch_testing auto-imports ordinary pytest modules during collection.
set_property(TEST autonomy_reference APPEND PROPERTY ENVIRONMENT
  "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1")

add_executable(recovery_view_routes test/recovery_view_routes.cpp)
target_compile_features(recovery_view_routes PRIVATE cxx_std_17)
target_include_directories(recovery_view_routes PRIVATE cpp)
ament_add_test(recovery_view_routes GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:recovery_view_routes>")
add_executable(depth_vacancy test/depth_vacancy.cpp)
add_dependencies(depth_vacancy recovery_defaults)
target_include_directories(depth_vacancy PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(depth_vacancy PRIVATE depth_core nlohmann_json::nlohmann_json)
ament_add_test(depth_vacancy GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:depth_vacancy>")
add_executable(depth_motion test/depth_motion.cpp)
add_dependencies(depth_motion recovery_defaults)
target_link_libraries(depth_motion PRIVATE depth_core)
ament_add_test(depth_motion GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:depth_motion>")
set(inspection_probe "${CMAKE_CURRENT_BINARY_DIR}/depth_inspection.cpp")
add_custom_command(OUTPUT "${inspection_probe}"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/generate_inspection_probe.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/cpp/recovery_node.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/depth_inspection.cpp.in" "${inspection_probe}"
  DEPENDS cpp/recovery_node.cpp test/depth_inspection.cpp.in test/generate_inspection_probe.py
  VERBATIM)
add_custom_target(inspection_fixture DEPENDS "${inspection_probe}")
add_executable(depth_inspection "${inspection_probe}")
add_dependencies(depth_inspection recovery_defaults inspection_fixture)
target_include_directories(depth_inspection PRIVATE test)
target_link_libraries(depth_inspection PRIVATE depth_core)
ament_add_test(depth_inspection GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:depth_inspection>")
add_executable(depth_mixed_inspection "${inspection_probe}")
add_dependencies(depth_mixed_inspection recovery_defaults inspection_fixture)
target_compile_definitions(depth_mixed_inspection PRIVATE ROVER_MIXED_INSPECTION)
target_include_directories(depth_mixed_inspection PRIVATE test)
target_link_libraries(depth_mixed_inspection PRIVATE depth_core)
ament_add_test(depth_mixed_inspection GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:depth_mixed_inspection>" TIMEOUT 120)

set(property_probe "${CMAKE_CURRENT_BINARY_DIR}/recovery_properties.cpp")
add_custom_command(OUTPUT "${property_probe}"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/generate_inspection_probe.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/cpp/recovery_node.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/recovery_properties.cpp.in" "${property_probe}"
  DEPENDS cpp/recovery_node.cpp test/recovery_properties.cpp.in test/depth_inspection.cpp.in
    test/generate_inspection_probe.py
  VERBATIM)
add_executable(recovery_properties "${property_probe}")
add_dependencies(recovery_properties recovery_defaults)
target_include_directories(recovery_properties PRIVATE test)
target_link_libraries(recovery_properties PRIVATE depth_core)
ament_add_test(recovery_properties GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "$<TARGET_FILE:recovery_properties>" TIMEOUT 120)

foreach(boundary joined door)
  set(probe "${CMAKE_CURRENT_BINARY_DIR}/recovery_${boundary}.cpp")
  add_custom_command(OUTPUT "${probe}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/generate_inspection_probe.py"
      "${CMAKE_CURRENT_SOURCE_DIR}/cpp/recovery_node.cpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/recovery_${boundary}.cpp.in" "${probe}"
    DEPENDS cpp/recovery_node.cpp test/recovery_${boundary}.cpp.in test/depth_inspection.cpp.in
      test/generate_inspection_probe.py VERBATIM)
  add_executable(recovery_${boundary} "${probe}")
  add_dependencies(recovery_${boundary} recovery_defaults)
  target_include_directories(recovery_${boundary} PRIVATE test)
  target_link_libraries(recovery_${boundary} PRIVATE depth_core)
  ament_add_test(recovery_${boundary} GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/check_recovery_boundaries.py"
      "$<TARGET_FILE:recovery_${boundary}>" "${boundary}" TIMEOUT 120)
endforeach()
