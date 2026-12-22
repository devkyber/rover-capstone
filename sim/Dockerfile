# Software-in-the-loop image: ROS 2 Humble + Nav2 + slam_toolbox (arm64 or amd64).
# The rover workspace is mounted at /ws/src and built inside the container.
FROM node:22.12.0-bookworm-slim AS station_test_runtime
FROM ros:humble-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
      ros-humble-rosbag2-storage-mcap ros-humble-tf-transformations \
      libeigen3-dev nlohmann-json3-dev ros-humble-rclcpp-components ros-humble-yaml-cpp-vendor \
      ros-humble-ament-cmake-pytest \
      python3-numpy python3-scipy python3-opencv python3-yaml python3-serial python3-pytest python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
# Astra's Station clock acceptance runs the shipped JavaScript in Node.
COPY --from=station_test_runtime /usr/local/bin/node /usr/local/bin/node
RUN node --version
WORKDIR /ws
