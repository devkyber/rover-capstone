cmake_minimum_required(VERSION 3.8)
project(rover_mppi_critics)

find_package(ament_cmake REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(xtensor REQUIRED)
find_package(xsimd REQUIRED)

# Same xtensor settings as nav2_mppi_controller (Humble): with xsimd the default
# allocator is aligned, which is part of the xt::xtensor type the critic reads.
set(XTENSOR_USE_XSIMD 1)
add_compile_options(-O3 -ffp-contract=fast -ffast-math -mtune=generic)

add_library(${PROJECT_NAME} SHARED src/swerve_steer_critic.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} xtensor xtensor::optimize xtensor::use_xsimd)
ament_target_dependencies(${PROJECT_NAME} nav2_mppi_controller pluginlib)

pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES critics.xml DESTINATION share/${PROJECT_NAME})
ament_package()
