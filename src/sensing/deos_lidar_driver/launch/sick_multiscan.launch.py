import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from deos_algorithms.ros_topic_layout import build_deos_topics


def _setup_lidar(context):
    root = LaunchConfiguration("deos_root").perform(context).strip() or "/deos"
    hostname = LaunchConfiguration("lidar_hostname").perform(context).strip() or "10.10.10.211"
    udp_receiver_ip = LaunchConfiguration("lidar_udp_receiver_ip").perform(context).strip() or "10.10.10.20"
    frame_id = LaunchConfiguration("lidar_frame_id").perform(context).strip() or "laser"
    enable_voxel = LaunchConfiguration("enable_voxel_downsample").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    topics = build_deos_topics(root)

    nodes = [
        Node(
            package="sick_scan_xd",
            executable="sick_generic_caller",
            name="sick_multiscan165",
            parameters=[{
                "hostname": hostname,
                "udp_receiver_ip": udp_receiver_ip,
                "scanner_type": "sick_multiscan",
                "frame_id": frame_id,
                "tf_publish_rate": 0.0,
                "timestamp_mode": 1,  # 1 = Raspberry Pi host system clock (ensures ApproximateTime sync with camera!)
            }],
            remappings=[
                ("/cloud_unstructured_fullframe", topics["sensors_lidar_cloud_unstructured_fullframe"]),
            ],
            output="screen",
            respawn=True,
            respawn_delay=2.0,
        )
    ]

    # Not: Tam sistemde (`deos_system.launch.py`) downsampling `perception.launch.py` içindeki
    # `deos_perception_container` içinde ComposableNode (intra-process zero-copy) olarak çalışır.
    # Yalnızca `sick_multiscan.launch.py` tek başına `enable_voxel_downsample:=true` ile
    # açıldığında C++20 `deos_lidar_preprocessor::voxel_filter_node` başlatılır.
    if enable_voxel:
        voxel_cfg = os.path.join(
            get_package_share_directory("deos_lidar_preprocessor"),
            "config",
            "faster_voxel_grid_filter.param.yaml",
        )
        nodes.append(
            Node(
                package="deos_lidar_preprocessor",
                executable="voxel_filter_node",
                name="lidar_voxel_filter_node",
                parameters=[
                    voxel_cfg,
                    {"deos_root": root},
                ],
                output="screen",
                respawn=True,
                respawn_delay=2.0,
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("lidar_hostname", default_value="10.10.10.211"),
        DeclareLaunchArgument("lidar_udp_receiver_ip", default_value="10.10.10.20"),
        DeclareLaunchArgument("lidar_frame_id", default_value="laser"),
        DeclareLaunchArgument("enable_voxel_downsample", default_value="false"),
        OpaqueFunction(function=_setup_lidar),
    ])
