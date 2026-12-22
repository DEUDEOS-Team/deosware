"""
DEOS Autoware-uyumlu merkezi ROS 2 topic hiyerarşisi.

Tüm yollar ``{deos_root}/...`` şeklindedir (varsayılan ``deos_root=/deos``).
C++20 karşılığı: ``deos_cpp_common/include/deos_cpp_common/topic_layout.hpp``.
"""


def _j(root: str, *segments: str) -> str:
    r = root.strip().rstrip("/")
    return "/".join((r,) + segments)


def build_deos_topics(deos_root: str) -> dict[str, str]:
    """Tek kök altında tüm otonom sürüş + VCU köprü graf topic tam yolları."""
    r = deos_root.strip().rstrip("/")
    j = lambda *p: _j(r, *p)
    return {
        # --- Sensing ---
        "sensors_camera_color": j("sensors", "camera", "color", "image_raw"),
        "sensors_camera_depth": j("sensors", "camera", "depth", "image_raw"),
        "sensors_camera_color_info": j("sensors", "camera", "color", "camera_info"),
        "sensors_camera_depth_info": j("sensors", "camera", "depth", "camera_info"),
        "sensors_imu": j("sensors", "imu", "data"),
        "sensors_gps_fix": j("sensors", "gps", "fix"),
        "sensors_gps_filtered": j("sensors", "gps", "filtered"),
        "sensors_lidar_points_downsampled": j("sensors", "lidar", "points_downsampled"),
        "sensors_lidar_cloud_unstructured_fullframe": j("sensors", "lidar", "cloud_unstructured_fullframe"),

        # --- Perception (2D YOLO + 3D LiCam Fusion + Road Segmentation) ---
        "perception_detections_2d": j("perception", "detections_2d"),
        "perception_stereo_detections": j("perception", "stereo", "detections"),
        "perception_stereo_detections_2d": j("perception", "stereo", "detections_2d"),
        "perception_lidar_obstacles": j("perception", "lidar", "obstacles"),
        "perception_detections_3d": j("perception", "detections_3d"),
        "perception_detections_3d_markers": j("perception", "detections_3d_markers"),
        "perception_lane_center_pts": j("perception", "lane", "center_pts"),
        "perception_lane_bounds": j("perception", "lane", "bounds"),
        "perception_lane_debug": j("perception", "lane", "debug"),
        "perception_lane_walls": j("perception", "lane", "walls"),

        # --- Behavior & Decision Outputs ---
        "perception_fusion_emergency_stop": j("perception", "fusion", "emergency_stop"),
        "perception_fusion_speed_cap": j("perception", "fusion", "speed_cap"),
        "perception_fusion_steering_override": j("perception", "fusion", "steering_override"),
        "perception_fusion_has_steering_override": j("perception", "fusion", "has_steering_override"),
        "perception_fusion_park_complete": j("perception", "fusion", "park_complete"),
        "perception_fusion_turn_permissions": j("perception", "fusion", "turn_permissions"),
        "perception_fusion_decision_debug": j("perception", "fusion", "decision_debug"),
        "perception_fusion_green_elapsed_s": j("perception", "fusion", "green_elapsed_s"),

        # --- Mission Planning ---
        "planning_steering_ref": j("planning", "steering_ref"),
        "planning_speed_limit": j("planning", "speed_limit"),
        "planning_current_task": j("planning", "current_task"),
        "planning_arrived": j("planning", "arrived"),
        "planning_park_mode": j("planning", "park_mode"),
        "planning_park_remaining_s": j("planning", "park_remaining_s"),
        "planning_in_tunnel": j("planning", "in_tunnel"),

        # --- Trajectory / Lane Follower ---
        "lane_steering_ref": j("lane", "steering_ref"),
        "lane_speed_limit": j("lane", "speed_limit"),

        # --- Localization ---
        "localization_odom_gps": j("localization", "odom", "gps"),
        "localization_odom_ekf": j("localization", "odom", "ekf"),
        "localization_odom_icp": j("localization", "odom", "icp"),
        "localization_odom_final": j("localization", "odom", "final"),

        # --- Control & Vehicle Gate ---
        "control_intent": j("control", "intent"),
        "control_cmd_vel": j("control", "cmd_vel"),

        # --- Hardware / VCU Bridge Interface ---
        "hardware_motion_enable": j("hardware", "motion_enable"),
        "hardware_autonomy_enable": j("hardware", "autonomy_enable"),
        "hardware_set_state": j("hardware", "set_state"),
        "vehicle_state_speed": j("vehicle", "state", "speed"),
        "vehicle_state_steering_angle": j("vehicle", "state", "steering_angle"),
        "vehicle_twist": j("vehicle", "twist"),
        "vehicle_vcu_state": j("vehicle", "state_machine", "state"),
        "vehicle_bms_voltage": j("vehicle", "bms", "voltage"),
        "vehicle_bms_soc": j("vehicle", "bms", "soc"),
        "vehicle_heartbeat": j("vehicle", "heartbeat"),

        # --- Safety & Lane Metrics ---
        "safety_emergency_stop": j("safety", "emergency_stop"),
        "safety_lane_violation": j("safety", "lane", "violation"),
        "safety_lane_violation_count": j("safety", "lane", "violation_count"),
        "safety_lane_violation_seconds": j("safety", "lane", "violation_seconds"),

        # --- Actuators (Lighting, Signals & Legacy STM32) ---
        "actuators_lights_headlight": j("actuators", "lights", "headlight"),
        "actuators_lights_brake": j("actuators", "lights", "brake"),
        "actuators_signals_left": j("actuators", "signals", "left"),
        "actuators_signals_right": j("actuators", "signals", "right"),
        "actuators_signals_hazard": j("actuators", "signals", "hazard"),
        "actuators_stm32_speed_delta_mps": j("actuators", "stm32", "speed_delta_mps"),
        "actuators_stm32_speed_target_mps": j("actuators", "stm32", "speed_target_mps"),
        "actuators_stm32_steering_deg": j("actuators", "stm32", "steering_deg"),
        "lighting_response": j("lighting", "response"),
        "network_ping": j("network", "ping"),
        "network_pong": j("network", "pong"),

        # --- System Monitor / MRM Failsafe ---
        "failsafe_out_emergency_stop": j("failsafe", "out", "emergency_stop"),
        "failsafe_out_speed_cap": j("failsafe", "out", "speed_cap"),
        "failsafe_out_diagnostics": j("failsafe", "out", "diagnostics"),
        "failsafe_in_fsm_reset": j("failsafe", "in", "fsm_reset"),
    }
