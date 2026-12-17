from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Autoware Planning Layer:
      - Mission Planner (GeoJSON RouteGraph + Dijkstra Replanning + ENU/Compass Navigation)
      - Behavior Planner (licam_fusion 3D Obstacles + 2D Signs/Lights + Parking + Slalom + Lighting)
    """
    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("mission_file", default_value="ros2_ws/missions/teknofest_gorev.geojson"),
        DeclareLaunchArgument("centerlines_file", default_value="ros2_ws/missions/teknofest_centerlines.geojson"),
        DeclareLaunchArgument("require_go_signal", default_value="true"),
        DeclareLaunchArgument("tunnel_mandatory", default_value="true"),
        DeclareLaunchArgument("hardware_motion_enable_topic", default_value="/deos/hardware/motion_enable"),
        DeclareLaunchArgument("hardware_motion_enable_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("autonomy_enable_topic", default_value="/deos/hardware/autonomy_enable"),

        Node(
            package="deos_mission_planner",
            executable="mission_planner_node",
            name="mission_planner_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "mission_file": LaunchConfiguration("mission_file"),
                "centerlines_file": LaunchConfiguration("centerlines_file"),
                "centerlines_round_decimals": 7,
                "require_go_signal": LaunchConfiguration("require_go_signal"),
                "go_topic": LaunchConfiguration("hardware_motion_enable_topic"),
                "heading_offset_deg": 0.0,
                "heading_source": "final_odom",
                "tunnel_mandatory": LaunchConfiguration("tunnel_mandatory"),
                "mission_only_reorder_by_nearest": True,
                "mission_only_keep_park_last": True,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
        Node(
            package="deos_behavior_planner",
            executable="behavior_planner_node",
            name="behavior_planner_node",
            parameters=[{
                "deos_root": LaunchConfiguration("deos_root"),
                "hardware_motion_enable_topic": LaunchConfiguration("hardware_motion_enable_topic"),
                "hardware_motion_enable_timeout_s": LaunchConfiguration("hardware_motion_enable_timeout_s"),
                "hardware_motion_enable_fail_safe_stop": True,
                "autonomy_enable_topic": LaunchConfiguration("autonomy_enable_topic"),
                "require_autonomy_enable": True,
            }],
            output="screen",
            respawn=True,
            respawn_delay=2,
        ),
    ])
