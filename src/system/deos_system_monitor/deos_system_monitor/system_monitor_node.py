import json
import time
from typing import Any

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, PointCloud2
from std_msgs.msg import Bool, Empty, Float32, Int32, String
from vision_msgs.msg import Detection2DArray, Detection3DArray

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger
from deos_system_monitor.control_evaluator import evaluate_control, twist_to_command_dict
from deos_system_monitor.decision_engine_core import FailSafeDecisionCore
from deos_system_monitor.planning_validator import PlanningValidator
from deos_system_monitor.safety_types import ControlStatus, FailSafeCommand, Health, PlanStatus


class SystemMonitorNode(Node):
    """
    Autoware-style DEOS System Health & Fail-Safe Supervisor.

    Monitors:
      - Sensors: Camera (/deos/sensors/camera/color/image_raw),
                 LiDAR (/deos/sensors/lidar/cloud_unstructured_fullframe),
                 STM32 IMU (/deos/sensors/imu/data via deos-ros2-bridge)
      - Perception: 3D LiDAR-Camera Fusion (/deos/perception/detections_3d from licam_fusion)
                    + 2D Detector (/deos/perception/detections_2d from yolo_detector_2d_node)
      - Planning: /deos/planning/speed_limit & /deos/planning/steering_ref
      - Control & Vehicle Feedback: /deos/control/cmd_vel vs /deos/vehicle/state/speed
                                    (gated by /deos/hardware/motion_enable)

    Publishes:
      - /deos/failsafe/out/emergency_stop (Bool -> consumed by vehicle_cmd_gate_node & deos_ros_bridge)
      - /deos/failsafe/out/speed_cap (Float32)
      - /deos/failsafe/out/diagnostics (String JSON)
      - /deos/vehicle/heartbeat (Empty, 10 Hz, BEST_EFFORT/KEEP_LAST(1)/VOLATILE -> Main STM32 watchdog)
    """

    def __init__(self) -> None:
        super().__init__("system_monitor_node")
        self.logger = DeosLogger(self.get_logger(), "system_monitor_node")

        self.declare_parameter("deos_root", "/deos")
        _T = build_deos_topics(str(self.get_parameter("deos_root").value))

        self.declare_parameter("camera_topic", _T["sensors_camera_color"])
        self.declare_parameter("lidar_topic", _T["sensors_lidar_cloud_unstructured_fullframe"])
        self.declare_parameter("imu_topic", _T["sensors_imu"])
        self.declare_parameter("detections_3d_topic", _T["perception_detections_3d"])
        self.declare_parameter("detections_2d_topic", _T["perception_detections_2d"])
        self.declare_parameter("planning_speed_topic", _T["planning_speed_limit"])
        self.declare_parameter("planning_steer_topic", _T["planning_steering_ref"])
        self.declare_parameter("cmd_vel_topic", _T["control_cmd_vel"])
        self.declare_parameter("vehicle_speed_topic", _T["vehicle_state_speed"])
        self.declare_parameter("vehicle_steer_topic", _T["vehicle_state_steering_angle"])
        self.declare_parameter("motion_enable_topic", _T["hardware_motion_enable"])
        self.declare_parameter("vehicle_heartbeat_topic", _T["vehicle_heartbeat"])
        self.declare_parameter("heartbeat_period_s", 0.1)  # 10 Hz (100 ms; STM32 timeout = 500 ms)

        self.declare_parameter("sensor_timeout_s", 0.5)
        self.declare_parameter("perception_timeout_s", 0.6)
        self.declare_parameter("planning_timeout_s", 0.5)
        self.declare_parameter("max_vehicle_speed_mps", 3.0)
        self.declare_parameter("max_wheel_angle_rad", 0.60)
        self.declare_parameter("wheelbase_m", 1.65)
        self.declare_parameter("planning_max_speed_mps", 4.0)
        self.declare_parameter("planning_max_curvature", 1.2)
        self.declare_parameter("planning_min_sensor_health", 0.45)
        self.declare_parameter("allow_planning_if_perception_degraded", True)
        self.declare_parameter("control_max_steering_ratio", 1.05)
        self.declare_parameter("control_max_throttle", 1.05)
        self.declare_parameter("control_max_brake", 1.05)
        self.declare_parameter("control_allowed_error", 1.5)
        self.declare_parameter("startup_grace_s", 5.0)
        self.declare_parameter("safety_lane_violation_topic", _T["safety_lane_violation"])
        self.declare_parameter("safety_lane_violation_count_topic", _T["safety_lane_violation_count"])
        self.declare_parameter("safety_lane_violation_seconds_topic", _T["safety_lane_violation_seconds"])
        self.declare_parameter("lane_violation_speed_cap", 0.5)

        self._node_start = time.monotonic()
        self._core = FailSafeDecisionCore()
        self._validator = PlanningValidator(
            {
                "max_speed": float(self.get_parameter("planning_max_speed_mps").value),
                "max_curvature": float(self.get_parameter("planning_max_curvature").value),
                "min_sensor_health": float(self.get_parameter("planning_min_sensor_health").value),
                "allow_planning_if_perception_degraded": bool(
                    self.get_parameter("allow_planning_if_perception_degraded").value
                ),
            }
        )

        self._cam_t: float | None = None
        self._lidar_t: float | None = None
        self._imu_t: float | None = None
        self._det3d_t: float | None = None
        self._det2d_t: float | None = None
        self._plan_speed_t: float | None = None
        self._plan_steer_t: float | None = None
        self._last_cmd_vel: Twist | None = None
        self._last_cmd_t: float | None = None
        self._vehicle_speed_mps: float = 0.0
        self._vehicle_speed_t: float | None = None
        self._vehicle_steer_rad: float = 0.0
        self._motion_enable: bool = False
        self._ctrl_track_err: float = 0.0
        self._plan_speed_val: float = 0.0
        self._plan_steer_val: float = 0.0
        self._lane_violation_active: bool = False
        self._lane_violation_count: int = 0
        self._lane_violation_seconds: float = 0.0

        t_out_estop = _T["failsafe_out_emergency_stop"]
        t_out_cap = _T["failsafe_out_speed_cap"]
        t_out_diag = _T["failsafe_out_diagnostics"]
        t_in_reset = _T["failsafe_in_fsm_reset"]

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(
            Image, str(self.get_parameter("camera_topic").value), self._on_cam, sensor_qos
        )
        self.create_subscription(
            PointCloud2, str(self.get_parameter("lidar_topic").value), self._on_lidar, sensor_qos
        )
        self.create_subscription(
            Imu, str(self.get_parameter("imu_topic").value), self._on_imu, 20
        )
        self.create_subscription(
            Detection3DArray,
            str(self.get_parameter("detections_3d_topic").value),
            self._on_det3d,
            10,
        )
        self.create_subscription(
            Detection2DArray,
            str(self.get_parameter("detections_2d_topic").value),
            self._on_det2d,
            10,
        )
        self.create_subscription(
            Float32,
            str(self.get_parameter("planning_speed_topic").value),
            self._on_plan_speed,
            10,
        )
        self.create_subscription(
            Float32,
            str(self.get_parameter("planning_steer_topic").value),
            self._on_plan_steer,
            10,
        )
        self.create_subscription(
            Twist, str(self.get_parameter("cmd_vel_topic").value), self._on_cmd_vel, 10
        )
        self.create_subscription(
            Float32,
            str(self.get_parameter("vehicle_speed_topic").value),
            self._on_vehicle_speed,
            10,
        )
        self.create_subscription(
            Float32,
            str(self.get_parameter("vehicle_steer_topic").value),
            self._on_vehicle_steer,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("motion_enable_topic").value),
            self._on_motion_enable,
            10,
        )
        self.create_subscription(Bool, t_in_reset, self._on_manual_reset, 10)
        self.create_subscription(
            Bool,
            str(self.get_parameter("safety_lane_violation_topic").value),
            self._on_lane_violation,
            10,
        )
        self.create_subscription(
            Int32,
            str(self.get_parameter("safety_lane_violation_count_topic").value),
            self._on_lane_violation_count,
            10,
        )
        self.create_subscription(
            Float32,
            str(self.get_parameter("safety_lane_violation_seconds_topic").value),
            self._on_lane_violation_seconds,
            10,
        )

        self._pub_estop = self.create_publisher(Bool, t_out_estop, 10)
        self._pub_cap = self.create_publisher(Float32, t_out_cap, 10)
        self._pub_status = self.create_publisher(String, t_out_diag, 10)

        # STM32 otonom canlılık watchdog heartbeat publisher (BEST_EFFORT, KEEP_LAST(1), VOLATILE)
        heartbeat_topic = str(self.get_parameter("vehicle_heartbeat_topic").value)
        heartbeat_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._hb_msg = Empty()
        self._pub_heartbeat = self.create_publisher(Empty, heartbeat_topic, heartbeat_qos)

        # Her iki timer doğrudan ROS 2 ana executor döngüsünde çalışır (ayrı background thread YOK).
        # Böylece düğüm kilitlenir veya çökerse heartbeat de kesilir ve STM32 500 ms içinde FAULT'a geçer.
        self.create_timer(0.05, self._tick)
        hb_period_s = max(0.02, min(0.20, float(self.get_parameter("heartbeat_period_s").value)))
        self.create_timer(hb_period_s, self._publish_heartbeat)

        self.logger.info(
            f"system_monitor_node ready — deos_root={str(self.get_parameter('deos_root').value)!r} "
            f"monitoring licam_fusion ({self.get_parameter('detections_3d_topic').value}) + STM32 IMU/speed | "
            f"heartbeat={heartbeat_topic} ({1.0 / hb_period_s:.1f} Hz)"
        )

    def _on_cam(self, _msg: Image) -> None:
        self._cam_t = time.monotonic()

    def _on_lidar(self, _msg: PointCloud2) -> None:
        self._lidar_t = time.monotonic()

    def _on_imu(self, _msg: Imu) -> None:
        self._imu_t = time.monotonic()

    def _on_det3d(self, _msg: Detection3DArray) -> None:
        self._det3d_t = time.monotonic()

    def _on_det2d(self, _msg: Detection2DArray) -> None:
        self._det2d_t = time.monotonic()

    def _on_plan_speed(self, msg: Float32) -> None:
        self._plan_speed_val = float(msg.data)
        self._plan_speed_t = time.monotonic()

    def _on_plan_steer(self, msg: Float32) -> None:
        self._plan_steer_val = float(msg.data)
        self._plan_steer_t = time.monotonic()

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_vel = msg
        self._last_cmd_t = time.monotonic()

    def _on_vehicle_speed(self, msg: Float32) -> None:
        self._vehicle_speed_mps = float(msg.data)
        self._vehicle_speed_t = time.monotonic()

    def _on_vehicle_steer(self, msg: Float32) -> None:
        self._vehicle_steer_rad = float(msg.data)

    def _on_motion_enable(self, msg: Bool) -> None:
        self._motion_enable = bool(msg.data)

    def _on_manual_reset(self, msg: Bool) -> None:
        if bool(msg.data):
            self._core.fsm.manual_reset()
            self._ctrl_track_err = 0.0
            self.logger.warning("Fail-safe FSM manuel reset -> NORMAL")

    def _on_lane_violation(self, msg: Bool) -> None:
        prev = self._lane_violation_active
        self._lane_violation_active = bool(msg.data)
        if self._lane_violation_active and not prev:
            self.logger.warning(
                f"SERIT_IHLALI basladi — toplam {self._lane_violation_count} ihlal, "
                f"{self._lane_violation_seconds:.1f}s"
            )

    def _on_lane_violation_count(self, msg: Int32) -> None:
        self._lane_violation_count = int(msg.data)

    def _on_lane_violation_seconds(self, msg: Float32) -> None:
        self._lane_violation_seconds = float(msg.data)

    def _sensor_health(self) -> Health:
        now = time.monotonic()
        grace = float(self.get_parameter("startup_grace_s").value)
        if (now - self._node_start) < grace:
            return Health(
                module_name="sensors",
                overall_score=1.0,
                is_healthy=True,
                status="OK",
                reason="startup grace",
            )

        timeout = float(self.get_parameter("sensor_timeout_s").value)
        status = "OK"
        confidence = 1.0
        reasons: list[str] = []

        def stale(last: float | None) -> bool:
            return last is None or (now - last) > timeout

        lost_count = 0
        if stale(self._cam_t):
            confidence -= 0.3
            reasons.append("Kamera Timeout")
            lost_count += 1
        if stale(self._lidar_t):
            confidence -= 0.3
            reasons.append("Lidar Timeout")
            lost_count += 1
        if stale(self._imu_t):
            confidence -= 0.3
            reasons.append("STM32 IMU Timeout")
            lost_count += 1

        if lost_count >= 2:
            status = "CRITICAL"
        elif lost_count == 1:
            status = "WARNING"

        confidence = max(0.0, min(1.0, confidence))
        is_healthy = status != "CRITICAL"
        return Health(
            module_name="sensors",
            overall_score=confidence,
            is_healthy=is_healthy,
            status=status,
            reason=" | ".join(reasons) if reasons else "Tum sensorler stabil",
        )

    def _perception_health(self) -> Health:
        now = time.monotonic()
        grace = float(self.get_parameter("startup_grace_s").value)
        if (now - self._node_start) < grace:
            return Health(
                module_name="perception",
                overall_score=1.0,
                is_healthy=True,
                status="OK",
                reason="startup grace",
            )

        timeout = float(self.get_parameter("perception_timeout_s").value)
        fresh_3d = self._det3d_t is not None and (now - self._det3d_t) <= timeout
        fresh_2d = self._det2d_t is not None and (now - self._det2d_t) <= timeout

        if fresh_3d and fresh_2d:
            return Health(
                module_name="perception",
                overall_score=1.0,
                is_healthy=True,
                status="OK",
                reason="3D licam_fusion ve 2D dedektor taze",
            )
        if fresh_3d or fresh_2d:
            missing = "licam_fusion 3D" if not fresh_3d else "2D dedektor"
            return Health(
                module_name="perception",
                overall_score=0.65,
                is_healthy=True,
                status="WARNING",
                reason=f"{missing} gecikti, kismi algilama aktif",
            )
        return Health(
            module_name="perception",
            overall_score=0.1,
            is_healthy=False,
            status="CRITICAL",
            reason="licam_fusion 3D ve 2D dedektor timeout",
        )

    def _build_plan_dict(self, speed_ratio: float, steer_ratio: float) -> dict[str, Any]:
        max_v = float(self.get_parameter("max_vehicle_speed_mps").value)
        target_speed = abs(speed_ratio) * max_v
        return {
            "target_speed": target_speed,
            "max_curvature": abs(steer_ratio),
            "trajectory": [(0.0, 0.0), (1.0, 0.0)],
            "collision_risk": False,
        }

    def _planning_status(self, sensor: Health, perception: Health) -> PlanStatus:
        now = time.monotonic()
        grace = float(self.get_parameter("startup_grace_s").value)
        if (now - self._node_start) < grace:
            return PlanStatus(is_valid=True, risk_level="SAFE", reason="startup grace")

        timeout = float(self.get_parameter("planning_timeout_s").value)
        has_ever_received = self._plan_speed_t is not None and self._plan_steer_t is not None
        if not has_ever_received:
            return PlanStatus(
                is_valid=True,
                risk_level="WARNING",
                reason="Planning dugumu henuz veri yayinlamadi",
            )

        plan_fresh = (
            self._plan_speed_t is not None
            and self._plan_steer_t is not None
            and (now - self._plan_speed_t) <= timeout
            and (now - self._plan_steer_t) <= timeout
        )
        if not plan_fresh:
            return PlanStatus(
                is_valid=False,
                risk_level="CRITICAL",
                reason="Planning verisi koptu (timeout)",
            )

        plan = self._build_plan_dict(self._plan_speed_val, self._plan_steer_val)
        return self._validator.validate(plan, sensor, perception)

    def _control_status(self) -> ControlStatus | None:
        if self._last_cmd_vel is None:
            return None

        now = time.monotonic()
        max_v = float(self.get_parameter("max_vehicle_speed_mps").value)
        max_wheel = float(self.get_parameter("max_wheel_angle_rad").value)
        wheelbase = float(self.get_parameter("wheelbase_m").value)

        cmd = twist_to_command_dict(self._last_cmd_vel, max_v, max_wheel, wheelbase)

        # Update smoothed speed tracking error when vehicle motion is active & telemetry is fresh
        prev_err = self._ctrl_track_err
        speed_fresh = self._vehicle_speed_t is not None and (now - self._vehicle_speed_t) <= 0.5
        if self._motion_enable and speed_fresh:
            target_v = max(0.0, float(self._last_cmd_vel.linear.x))
            inst_err = abs(target_v - abs(self._vehicle_speed_mps))
            smoothed_err = 0.85 * prev_err + 0.15 * inst_err
        else:
            smoothed_err = 0.85 * prev_err

        cfg: dict[str, Any] = {
            "max_steering_angle": float(self.get_parameter("control_max_steering_ratio").value),
            "max_throttle": float(self.get_parameter("control_max_throttle").value),
            "max_brake": float(self.get_parameter("control_max_brake").value),
            "allowed_error_threshold": float(self.get_parameter("control_allowed_error").value),
        }
        st, new_err = evaluate_control(cmd, {"tracking_error": smoothed_err}, cfg, prev_err)
        self._ctrl_track_err = new_err
        return st

    def _tick(self) -> None:
        sensor_h = self._sensor_health()
        perc_h = self._perception_health()
        plan_s = self._planning_status(sensor_h, perc_h)
        ctrl_s = self._control_status()

        cmd = self._core.evaluate(sensor_h, perc_h, plan_s, ctrl_s)

        estop = cmd.action == "EMERGENCY_STOP"
        cap = self._speed_cap_from_command(cmd)

        if self._lane_violation_active and not estop:
            violation_cap = float(self.get_parameter("lane_violation_speed_cap").value)
            cap = min(cap, violation_cap)

        self._pub_estop.publish(Bool(data=estop))
        self._pub_cap.publish(Float32(data=float(cap)))
        self._pub_status.publish(
            String(
                data=json.dumps(
                    {
                        "fsm": self._core.fsm.get_state().name,
                        "action": cmd.action,
                        "speed_cap": cap,
                        "request_emergency_stop": estop,
                        "reason": cmd.reason,
                        "motion_enable": self._motion_enable,
                        "vehicle_speed_mps": round(self._vehicle_speed_mps, 2),
                        "speed_tracking_err": round(self._ctrl_track_err, 3),
                        "lane_violation_active": self._lane_violation_active,
                        "lane_violation_count": self._lane_violation_count,
                        "lane_violation_seconds": round(self._lane_violation_seconds, 1),
                    },
                    ensure_ascii=False,
                )
            )
        )

    def _publish_heartbeat(self) -> None:
        """Main STM32 otonom canlılık watchdog'u için 10 Hz boş heartbeat yayınlar."""
        self._pub_heartbeat.publish(self._hb_msg)

    @staticmethod
    def _speed_cap_from_command(cmd: FailSafeCommand) -> float:
        if cmd.action == "EMERGENCY_STOP":
            return 0.0
        if cmd.action == "SLOW_DOWN":
            return 0.2
        if cmd.action == "CAREFUL":
            return 0.5
        return 1.0


def main(args: Any = None) -> None:
    rclpy.init(args=args)
    node = SystemMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__":
    main()
