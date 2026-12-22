from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from deos_algorithms.ros_topic_layout import build_deos_topics

_T0 = build_deos_topics("/deos")


def generate_launch_description():
    """
    DEOS Autoware-Style Master System Launch (`deos_system.launch.py`).

    Orchestrates all 6 layered launch files:
      1. sensor_kit_calibration.launch.py  (Static TFs: base_link -> laser, camera, imu, gps)
      2. sensing.launch.py                 (RealSense RGB + GNSS + SICK Multiscan165 LiDAR)
      3. perception.launch.py              (Hailo-8 2D Detector & Road Seg + C++ licam_fusion)
      4. localization.launch.py            (EKF/NavSat + Wheel Twist + PCL NDT + Odom Selector)
      5. planning.launch.py                (Mission Planner + Behavior Planner)
      6. control.launch.py                 (Lane Follower + System Monitor + Vehicle Cmd Gate)
    """
    bringup_share = get_package_share_directory("deos_bringup")
    launch_dir = os.path.join(bringup_share, "launch")

    bag_dir = f"/ros2_ws/bags/{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}"
    bag_topics = [
        _T0["sensors_gps_fix"],
        _T0["sensors_imu"],
        _T0["perception_detections_2d"],
        _T0["perception_detections_3d"],
        _T0["perception_lane_bounds"],
        _T0["perception_fusion_emergency_stop"],
        _T0["perception_fusion_speed_cap"],
        _T0["perception_fusion_steering_override"],
        _T0["perception_fusion_has_steering_override"],
        _T0["perception_fusion_decision_debug"],
        _T0["perception_fusion_green_elapsed_s"],
        _T0["perception_fusion_turn_permissions"],
        _T0["perception_fusion_park_complete"],
        _T0["planning_steering_ref"],
        _T0["planning_speed_limit"],
        _T0["planning_current_task"],
        _T0["planning_arrived"],
        _T0["planning_park_mode"],
        _T0["planning_in_tunnel"],
        _T0["lane_steering_ref"],
        _T0["lane_speed_limit"],
        _T0["localization_odom_final"],
        _T0["hardware_motion_enable"],
        _T0["hardware_autonomy_enable"],
        _T0["vehicle_state_speed"],
        _T0["vehicle_state_steering_angle"],
        _T0["vehicle_twist"],
        _T0["vehicle_heartbeat"],
        _T0["control_cmd_vel"],
        _T0["actuators_lights_headlight"],
        _T0["actuators_lights_brake"],
        _T0["actuators_signals_left"],
        _T0["actuators_signals_right"],
        _T0["actuators_signals_hazard"],
        _T0["safety_emergency_stop"],
        _T0["safety_lane_violation"],
        _T0["failsafe_out_emergency_stop"],
        _T0["failsafe_out_speed_cap"],
        _T0["failsafe_out_diagnostics"],
    ]

    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("mission_file", default_value="ros2_ws/missions/teknofest_gorev.geojson"),
        DeclareLaunchArgument("centerlines_file", default_value="ros2_ws/missions/teknofest_centerlines.geojson"),
        DeclareLaunchArgument("detection_model_path", default_value="/ros2_ws/models/yolov8s.hef"),
        DeclareLaunchArgument("detection_classes_file", default_value=""),
        DeclareLaunchArgument("lane_model_path", default_value="/ros2_ws/models/model.hef"),
        DeclareLaunchArgument("lidar_hostname", default_value="10.10.10.211"),
        DeclareLaunchArgument("lidar_udp_receiver_ip", default_value="10.10.10.20"),
        DeclareLaunchArgument("enable_licam_fusion", default_value="true"),
        DeclareLaunchArgument("enable_voxel_downsample", default_value="true"),
        DeclareLaunchArgument("voxel_filter_param_file", default_value=""),
        DeclareLaunchArgument("enable_pcl_localization", default_value="true"),
        DeclareLaunchArgument("split_hailo_processes", default_value="false"),
        DeclareLaunchArgument("publish_sensor_tfs", default_value="true"),
        DeclareLaunchArgument("require_go_signal", default_value="true"),
        DeclareLaunchArgument("tunnel_mandatory", default_value="true"),
        DeclareLaunchArgument("enable_rosbag", default_value="false"),
        DeclareLaunchArgument("max_speed_mps", default_value="3.0"),
        DeclareLaunchArgument("wheelbase_m", default_value="1.65"),
        DeclareLaunchArgument("max_wheel_angle_rad", default_value="0.60"),
        DeclareLaunchArgument("lidar_x", default_value="0.95"),
        DeclareLaunchArgument("lidar_y", default_value="0.00"),
        DeclareLaunchArgument("lidar_z", default_value="1.47"),
        DeclareLaunchArgument("cam_x", default_value="0.95"),
        DeclareLaunchArgument("cam_y", default_value="0.02"),
        DeclareLaunchArgument("cam_z", default_value="1.37"),
        DeclareLaunchArgument(
            "hardware_motion_enable_topic",
            default_value=_T0["hardware_motion_enable"],
        ),
        DeclareLaunchArgument("hardware_motion_enable_timeout_s", default_value="0.5"),
        DeclareLaunchArgument(
            "autonomy_enable_topic",
            default_value=_T0["hardware_autonomy_enable"],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "sensor_kit_calibration.launch.py")),
            condition=IfCondition(LaunchConfiguration("publish_sensor_tfs")),
            launch_arguments={
                "lidar_x": LaunchConfiguration("lidar_x"),
                "lidar_y": LaunchConfiguration("lidar_y"),
                "lidar_z": LaunchConfiguration("lidar_z"),
                "cam_x": LaunchConfiguration("cam_x"),
                "cam_y": LaunchConfiguration("cam_y"),
                "cam_z": LaunchConfiguration("cam_z"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "sensing.launch.py")),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "lidar_hostname": LaunchConfiguration("lidar_hostname"),
                "lidar_udp_receiver_ip": LaunchConfiguration("lidar_udp_receiver_ip"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "perception.launch.py")),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "detection_model_path": LaunchConfiguration("detection_model_path"),
                "detection_classes_file": LaunchConfiguration("detection_classes_file"),
                "lane_model_path": LaunchConfiguration("lane_model_path"),
                "split_hailo_processes": LaunchConfiguration("split_hailo_processes"),
                "enable_licam_fusion": LaunchConfiguration("enable_licam_fusion"),
                "enable_voxel_downsample": LaunchConfiguration("enable_voxel_downsample"),
                "voxel_filter_param_file": LaunchConfiguration("voxel_filter_param_file"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "localization.launch.py")),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "enable_pcl_localization": LaunchConfiguration("enable_pcl_localization"),
                "use_downsampled_cloud": LaunchConfiguration("enable_voxel_downsample"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "planning.launch.py")),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "mission_file": LaunchConfiguration("mission_file"),
                "centerlines_file": LaunchConfiguration("centerlines_file"),
                "require_go_signal": LaunchConfiguration("require_go_signal"),
                "tunnel_mandatory": LaunchConfiguration("tunnel_mandatory"),
                "hardware_motion_enable_topic": LaunchConfiguration("hardware_motion_enable_topic"),
                "hardware_motion_enable_timeout_s": LaunchConfiguration("hardware_motion_enable_timeout_s"),
                "autonomy_enable_topic": LaunchConfiguration("autonomy_enable_topic"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "control.launch.py")),
            launch_arguments={
                "deos_root": LaunchConfiguration("deos_root"),
                "max_speed_mps": LaunchConfiguration("max_speed_mps"),
                "wheelbase_m": LaunchConfiguration("wheelbase_m"),
                "max_wheel_angle_rad": LaunchConfiguration("max_wheel_angle_rad"),
                "hardware_motion_enable_topic": LaunchConfiguration("hardware_motion_enable_topic"),
                "hardware_motion_enable_timeout_s": LaunchConfiguration("hardware_motion_enable_timeout_s"),
                "autonomy_enable_topic": LaunchConfiguration("autonomy_enable_topic"),
            }.items(),
        ),
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", bag_dir] + bag_topics,
            condition=IfCondition(LaunchConfiguration("enable_rosbag")),
            output="screen",
        ),
    ])
