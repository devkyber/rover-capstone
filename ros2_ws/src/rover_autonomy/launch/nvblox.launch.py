"""3-D reconstruction with NVIDIA nvblox on the Jetson GPU (prepared, not yet run).

nvblox fuses D455 depth into a TSDF/ESDF voxel map at 5 cm and publishes a 2-D
distance slice that Nav2 can use as a costmap source. It sees what the single
LiDAR plane misses (table tops, overhangs, low boxes) and, unlike the per-frame
depth_filter, it remembers free space it has seen, so a floor that returns no
depth does not box the rover in.

Needs Isaac ROS nvblox (JetPack 6, ROS 2 Humble), normally from the Isaac ROS
container; this file only starts the node with the rover's topics and frames:

    ros2 launch rover_autonomy nvblox.launch.py

Output: /nvblox_node/static_map_slice (nvblox_msgs/DistanceMapSlice),
/nvblox_node/mesh (for RViz/Foxglove). The costmap plugin is
nvblox_nav2::NvbloxCostmapLayer (see docs/06_autonomy.md).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("nvblox_ros")
    except Exception:
        return LaunchDescription([LogInfo(msg="nvblox_ros is not installed: see docs/06_autonomy.md")])
    return LaunchDescription([
        DeclareLaunchArgument("voxel_size", default_value="0.05"),
        Node(package="nvblox_ros", executable="nvblox_node", name="nvblox_node", output="screen",
             parameters=[{
                 "global_frame": "odom",
                 "voxel_size": LaunchConfiguration("voxel_size"),
                 "use_depth": True, "use_color": False, "use_lidar": False,
                 "esdf_2d": True, "esdf_slice_height": 0.10,      # 5 cm camera, 20 cm rover
                 "esdf_2d_min_height": 0.02, "esdf_2d_max_height": 0.30,
                 "max_back_projection_distance": 4.5,
             }],
             remappings=[("depth/image", "/camera/camera/depth/image_rect_raw"),
                         ("depth/camera_info", "/camera/camera/depth/camera_info")]),
    ])
