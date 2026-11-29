from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Autoware-style static sensor kit calibration (REP-103: +X forward, +Y left, +Z up).
    LiDAR and RealSense D415 Camera are vertically stacked at x=0.95 m with
    configurable vertical (z=1.47 vs z=1.37) and lateral lens offset (y=0.02 m).
    """
    return LaunchDescription([
        DeclareLaunchArgument("lidar_x", default_value="0.95"),
        DeclareLaunchArgument("lidar_y", default_value="0.00"),
        DeclareLaunchArgument("lidar_z", default_value="1.47"),
        DeclareLaunchArgument("lidar_roll", default_value="0.0"),
        DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
        DeclareLaunchArgument("lidar_yaw", default_value="0.0"),

        DeclareLaunchArgument("cam_x", default_value="0.95"),
        DeclareLaunchArgument("cam_y", default_value="0.02"),
        DeclareLaunchArgument("cam_z", default_value="1.37"),
        DeclareLaunchArgument("cam_roll", default_value="0.0"),
        DeclareLaunchArgument("cam_pitch", default_value="0.0"),
        DeclareLaunchArgument("cam_yaw", default_value="0.0"),

        DeclareLaunchArgument("imu_x", default_value="0.00"),
        DeclareLaunchArgument("imu_y", default_value="0.00"),
        DeclareLaunchArgument("imu_z", default_value="0.35"),

        DeclareLaunchArgument("gps_x", default_value="-0.20"),
        DeclareLaunchArgument("gps_y", default_value="0.00"),
        DeclareLaunchArgument("gps_z", default_value="1.45"),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_lidar_tf",
            arguments=[
                "--x", LaunchConfiguration("lidar_x"),
                "--y", LaunchConfiguration("lidar_y"),
                "--z", LaunchConfiguration("lidar_z"),
                "--roll", LaunchConfiguration("lidar_roll"),
                "--pitch", LaunchConfiguration("lidar_pitch"),
                "--yaw", LaunchConfiguration("lidar_yaw"),
                "--frame-id", "base_link",
                "--child-frame-id", "laser",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_to_cloud_alias_tf",
            arguments=[
                "--x", "0.0", "--y", "0.0", "--z", "0.0",
                "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
                "--frame-id", "laser",
                "--child-frame-id", "cloud",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_camera_link_tf",
            arguments=[
                "--x", LaunchConfiguration("cam_x"),
                "--y", LaunchConfiguration("cam_y"),
                "--z", LaunchConfiguration("cam_z"),
                "--roll", LaunchConfiguration("cam_roll"),
                "--pitch", LaunchConfiguration("cam_pitch"),
                "--yaw", LaunchConfiguration("cam_yaw"),
                "--frame-id", "base_link",
                "--child-frame-id", "camera_link",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="camera_link_to_optical_tf",
            arguments=[
                "--x", "0.0", "--y", "0.0", "--z", "0.0",
                "--qx", "-0.5", "--qy", "0.5", "--qz", "-0.5", "--qw", "0.5",
                "--frame-id", "camera_link",
                "--child-frame-id", "camera_color_frame",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_imu_tf",
            arguments=[
                "--x", LaunchConfiguration("imu_x"),
                "--y", LaunchConfiguration("imu_y"),
                "--z", LaunchConfiguration("imu_z"),
                "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
                "--frame-id", "base_link",
                "--child-frame-id", "imu_link",
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_gps_tf",
            arguments=[
                "--x", LaunchConfiguration("gps_x"),
                "--y", LaunchConfiguration("gps_y"),
                "--z", LaunchConfiguration("gps_z"),
                "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
                "--frame-id", "base_link",
                "--child-frame-id", "gps_link",
            ],
        ),
    ])
