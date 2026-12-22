import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Autoware Sensing Layer:
      - RealSense D415 RGB camera (deos_camera_driver)
      - Quectel L86 GNSS receiver (deos_gnss_driver)
      - SICK Multiscan165 3D LiDAR with host timestamp sync (deos_lidar_driver)
      Note: 6-DOF IMU is streamed directly from STM32 over UDP via deos-ros2-bridge.
    """
    lidar_share = get_package_share_directory("deos_lidar_driver")

    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("lidar_hostname", default_value="10.10.10.211"),
        DeclareLaunchArgument("lidar_udp_receiver_ip", default_value="10.10.10.20"),
        DeclareLaunchArgument("enable_camera_depth", default_value="false"),

        Node(
            package="deos_camera_driver",
            executable="realsense_camera_node",
            name="realsense_camera_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "enable_depth": LaunchConfiguration("enable_camera_depth"),
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
        Node(
            package="deos_gnss_driver",
            executable="gnss_driver_node",
            name="gnss_driver_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_share, "launch", "sick_multiscan.launch.py")
            ),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "lidar_hostname": LaunchConfiguration("lidar_hostname"),
                "lidar_udp_receiver_ip": LaunchConfiguration("lidar_udp_receiver_ip"),
                "lidar_frame_id": "laser",
                "enable_voxel_downsample": "false",
            }.items(),
        ),
    ])
