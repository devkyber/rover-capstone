cmake_minimum_required(VERSION 3.8)
project(rover_mppi_critics)

find_package(ament_cmake REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(xtensor REQUIRED)
find_package(xsimd REQUIRED)

# Same xtensor settings as nav2_mppi_controller (Humble): with xsimd the default
# allocator is aligned, which is part of the xt::xtensor type the critic reads.
set(XTENSOR_USE_XSIMD 1)
add_compile_options(-O3 -ffp-contract=fast -mtune=generic)
# Keep finite-value validation in PeopleCritic. The steering critic keeps its existing flags.
set_source_files_properties(src/swerve_steer_critic.cpp PROPERTIES COMPILE_OPTIONS -ffast-math)

add_library(${PROJECT_NAME} SHARED src/swerve_steer_critic.cpp src/people_critic.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} xtensor xtensor::optimize xtensor::use_xsimd)
ament_target_dependencies(${PROJECT_NAME} nav2_mppi_controller pluginlib rclcpp rover_interfaces tf2)

pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_steering_heading test/test_steering_heading.cpp)
  target_compile_features(test_steering_heading PRIVATE cxx_std_17)
  add_test(NAME steering_heading COMMAND test_steering_heading)
  add_executable(test_people_cost test/test_people_cost.cpp)
  target_compile_features(test_people_cost PRIVATE cxx_std_17)
  add_test(NAME people_cost COMMAND test_people_cost)
endif()
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES critics.xml DESTINATION share/${PROJECT_NAME})
ament_package()
