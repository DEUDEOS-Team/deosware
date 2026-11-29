from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Autoware Control & System Safety Layer:
      - Trajectory Follower (lane_follower_node)
      - System Health & Fail-Safe Monitor (system_monitor_node)
      - Vehicle Command Gate (vehicle_cmd_gate_node -> inverse-Ackermann REP-103 /deos/control/cmd_vel)
    """
    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("max_speed_mps", default_value="3.0"),
        DeclareLaunchArgument("wheelbase_m", default_value="1.65"),
        DeclareLaunchArgument("max_wheel_angle_rad", default_value="0.60"),
        DeclareLaunchArgument("hardware_motion_enable_topic", default_value="/deos/hardware/motion_enable"),
        DeclareLaunchArgument("hardware_motion_enable_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("autonomy_enable_topic", default_value="/deos/hardware/autonomy_enable"),

        Node(
            package="deos_trajectory_follower",
            executable="lane_follower_node",
            name="lane_follower_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "use_intent": False,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
        Node(
            package="deos_system_monitor",
            executable="system_monitor_node",
            name="system_monitor_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "max_vehicle_speed_mps": LaunchConfiguration("max_speed_mps"),
                "max_wheel_angle_rad": LaunchConfiguration("max_wheel_angle_rad"),
                "wheelbase_m": LaunchConfiguration("wheelbase_m"),
                "planning_max_speed_mps": 4.0,
                "startup_grace_s": 5.0,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
        Node(
            package="deos_vehicle_cmd_gate",
            executable="vehicle_cmd_gate_node",
            name="vehicle_cmd_gate_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "max_speed_mps": LaunchConfiguration("max_speed_mps"),
                "wheelbase_m": LaunchConfiguration("wheelbase_m"),
                "max_wheel_angle_rad": LaunchConfiguration("max_wheel_angle_rad"),
                "subscribe_hardware_motion_enable": True,
                "hardware_motion_enable_topic": LaunchConfiguration("hardware_motion_enable_topic"),
                "hardware_motion_enable_timeout_s": LaunchConfiguration("hardware_motion_enable_timeout_s"),
                "hardware_motion_enable_fail_safe_stop": True,
                "subscribe_autonomy_enable": True,
                "autonomy_enable_topic": LaunchConfiguration("autonomy_enable_topic"),
                "subscribe_failsafe": True,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
    ])
