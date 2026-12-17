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

    if enable_voxel:
        nodes.append(
            Node(
                package="pcl_ros",
                executable="filter_voxel_grid_node",
                name="lidar_voxel_downsample_node",
                parameters=[{
                    "filter_field_name": "z",
                    "filter_limit_min": -0.5,
                    "filter_limit_max": 2.5,
                    "filter_limit_negative": False,
                    "leaf_size": 0.15,
                }],
                remappings=[
                    ("input", topics["sensors_lidar_cloud_unstructured_fullframe"]),
                    ("output", topics["sensors_lidar_points_downsampled"]),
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
