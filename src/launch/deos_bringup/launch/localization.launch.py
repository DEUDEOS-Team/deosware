import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from deos_algorithms.ros_topic_layout import build_deos_topics


def _setup_localization(context):
    dr = LaunchConfiguration("deos_root").perform(context).strip() or "/deos"
    enable_pcl = LaunchConfiguration("enable_pcl_localization").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    use_downsampled = LaunchConfiguration("use_downsampled_cloud").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    T = build_deos_topics(dr)
    pcl_cloud_topic = (
        T["sensors_lidar_points_downsampled"]
        if use_downsampled
        else T["sensors_lidar_cloud_unstructured_fullframe"]
    )

    loc_share = get_package_share_directory("deos_localization_fusion")
    pcl_share = get_package_share_directory("pcl_localization_ros2")

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(loc_share, "launch", "ekf_localization.launch.py")
            ),
            launch_arguments={
                "deos_root": dr,
                "imu_topic": T["sensors_imu"],
                "gps_fix_topic": T["sensors_gps_fix"],
                "gps_filtered_topic": T["sensors_gps_filtered"],
                "odometry_gps_topic": T["localization_odom_gps"],
                "odom_ekf_out_topic": T["localization_odom_ekf"],
                "vehicle_twist_topic": T["vehicle_twist"],
            }.items(),
        ),
        Node(
            package="deos_localization_fusion",
            executable="odom_selector_node",
            name="odom_selector_node",
            parameters=[{
                "deos_root": dr,
                "icp_timeout_s": 0.25,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
    ]

    if enable_pcl:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pcl_share, "launch", "pcl_localization.launch.py")
                ),
                launch_arguments={
                    "localization_param_dir": os.path.join(pcl_share, "param", "localization.yaml"),
                    "cloud_topic": pcl_cloud_topic,
                    "odom_topic": T["localization_odom_ekf"],
                    "imu_topic": T["sensors_imu"],
                    "icp_odom_topic": T["localization_odom_icp"],
                    "publish_static_sensor_tfs": "false",
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    """
    Autoware Localization Layer:
      - EKF + NavSat Transform (GNSS + STM32 IMU + STM32 Wheel Twist)
      - 3D LiDAR NDT/GICP Map Localization (pcl_localization_ros2)
      - Level-3 Odometry Selector (odom_selector_node -> /deos/localization/odom/final)
    """
    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("enable_pcl_localization", default_value="true"),
        DeclareLaunchArgument("use_downsampled_cloud", default_value="true"),
        OpaqueFunction(function=_setup_localization),
    ])
