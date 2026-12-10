# Software-in-the-loop image: ROS 2 Humble + Nav2 + slam_toolbox (arm64 or amd64).
# The rover workspace is mounted at /ws/src and built inside the container.
FROM ros:humble-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
      ros-humble-rosbag2-storage-mcap ros-humble-tf-transformations \
      python3-numpy python3-yaml python3-serial python3-pytest python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
