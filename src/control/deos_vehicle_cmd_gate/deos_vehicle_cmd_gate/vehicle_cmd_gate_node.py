from __future__ import annotations

"""
vehicle_cmd_gate_node — Autoware Tarzı Nihai Komut Kapısı ve REP-103 Ackermann Dönüştürücüsü.

Kritik Köprü Uyumluluğu (`deos_ros_bridge`):
  1) Dahili DEOS modüllerinin ürettiği normalize direksiyon oranını (`steer_ratio ∈ [-1, +1]`,
     `+` = sağ, `-` = sol) standart **ROS REP-103 Ön Tekerlek Açısına (`delta_rad ∈ [-0.60, +0.60]`,
     `+` = SOL, `-` = SAĞ)** dönüştürür.
  2) `deos_ros_bridge` içindeki `atan(L * omega / v)` formülüyle düşük hızlarda doyuma girmemek
     ve her hızda bire bir aynı ön tekerlek açısını üretmek için gerçek fiziksel Ackermann
     açısal hızını (`omega = v * tan(delta_rad) / wheelbase`) `/deos/control/cmd_vel` olarak yayınlar.
  3) Fren lambasını (`/deos/actuators/lights/brake`) duruş, yavaşlama ve acil durdurma durumlarında
     otomatik olarak yakar/söndürür.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger


class VehicleCmdGateNode(Node):
    PERCEPTION_TIMEOUT_S = 0.25

    def __init__(self) -> None:
        super().__init__("vehicle_cmd_gate_node")
        self.logger = DeosLogger(self.get_logger(), "vehicle_cmd_gate_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))

        # Fiziksel Araç Parametreleri (deos_ros_bridge ile bire bir eşleşmeli!)
        self.declare_parameter("max_speed_mps", 3.0)
        self.declare_parameter("wheelbase_m", 2.0)
        self.declare_parameter("max_steering_angle_rad", 0.60)  # ~34.4° ön tekerlek açısı

        self.declare_parameter("safety_emergency_stop_pulse_count", 3)
        self.declare_parameter("publish_cmd_vel_in_emergency", True)
        self.declare_parameter("publish_safety_emergency_stop_false_on_clear", True)

        self.declare_parameter("use_lane_control", True)
        self.declare_parameter("lane_steering_topic", topics["lane_steering_ref"])
        self.declare_parameter("lane_speed_topic", topics["lane_speed_limit"])
        self.declare_parameter("lane_timeout_s", 0.25)

        self.declare_parameter("subscribe_hardware_motion_enable", True)
        self.declare_parameter("hardware_motion_enable_topic", topics["hardware_motion_enable"])
        self.declare_parameter("hardware_motion_enable_timeout_s", 0.5)
        self.declare_parameter("hardware_motion_enable_fail_safe_stop", True)

        self.declare_parameter("subscribe_autonomy_enable", True)
        self.declare_parameter("autonomy_enable_topic", topics["hardware_autonomy_enable"])
        self.declare_parameter("subscribe_failsafe", True)

        self.declare_parameter("green_elapsed_s_topic", topics["perception_fusion_green_elapsed_s"])
        self.declare_parameter("perception_emergency_stop_topic", topics["perception_fusion_emergency_stop"])
        self.declare_parameter("perception_speed_cap_topic", topics["perception_fusion_speed_cap"])
        self.declare_parameter("perception_steering_override_topic", topics["perception_fusion_steering_override"])
        self.declare_parameter(
            "perception_has_steering_override_topic", topics["perception_fusion_has_steering_override"]
        )
        self.declare_parameter("planning_steering_ref_topic", topics["planning_steering_ref"])
        self.declare_parameter("planning_speed_limit_topic", topics["planning_speed_limit"])
        self.declare_parameter("cmd_vel_topic", topics["control_cmd_vel"])
        self.declare_parameter("safety_emergency_stop_topic", topics["safety_emergency_stop"])
        self.declare_parameter("brake_light_topic", topics["actuators_lights_brake"])

        self._max_speed = float(self.get_parameter("max_speed_mps").value)
        self._wheelbase = max(0.2, float(self.get_parameter("wheelbase_m").value))
        self._max_wheel_rad = max(0.05, float(self.get_parameter("max_steering_angle_rad").value))

        self._emergency_stop = False
        self._speed_cap = 1.0
        self._steer_override = 0.0
        self._has_steer_override = False
        self._perception_stamp = 0.0

        self._plan_steer = 0.0
        self._plan_speed = 0.0
        self._lane_steer = 0.0
        self._lane_speed = 0.0
        self._lane_stamp = 0.0

        self._prev_emergency_active = False
        self._safety_estop_pulse_remaining = 0
        self._prev_raw_estop = False
        self._last_cmd_speed = 0.0

        self._hw_motion_enable = False
        self._hw_motion_stamp = 0.0
        self._autonomy_enable = True

        self._failsafe_estop = False
        self._failsafe_speed_cap = 1.0
        self._green_elapsed_s = -1.0

        # Subscriptions
        self.create_subscription(
            Bool, str(self.get_parameter("perception_emergency_stop_topic").value), self._estop_cb, 10
        )
        self.create_subscription(
            Float32, str(self.get_parameter("perception_speed_cap_topic").value), self._speed_cap_cb, 10
        )
        self.create_subscription(
            Float32, str(self.get_parameter("perception_steering_override_topic").value), self._steer_ovr_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("perception_has_steering_override_topic").value), self._has_steer_cb, 10
        )
        self.create_subscription(
            Float32, str(self.get_parameter("planning_steering_ref_topic").value), self._plan_steer_cb, 10
        )
        self.create_subscription(
            Float32, str(self.get_parameter("planning_speed_limit_topic").value), self._plan_speed_cb, 10
        )

        if bool(self.get_parameter("use_lane_control").value):
            self.create_subscription(
                Float32, str(self.get_parameter("lane_steering_topic").value), self._lane_steer_cb, 10
            )
            self.create_subscription(
                Float32, str(self.get_parameter("lane_speed_topic").value), self._lane_speed_cb, 10
            )

        if bool(self.get_parameter("subscribe_hardware_motion_enable").value):
            self.create_subscription(
                Bool, str(self.get_parameter("hardware_motion_enable_topic").value), self._hw_motion_enable_cb, 10
            )

        if bool(self.get_parameter("subscribe_autonomy_enable").value):
            self.create_subscription(
                Bool, str(self.get_parameter("autonomy_enable_topic").value), self._autonomy_enable_cb, 10
            )

        if bool(self.get_parameter("subscribe_failsafe").value):
            self.create_subscription(Bool, topics["failsafe_out_emergency_stop"], self._failsafe_estop_cb, 10)
            self.create_subscription(Float32, topics["failsafe_out_speed_cap"], self._failsafe_speed_cap_cb, 10)

        self.create_subscription(
            Float32, str(self.get_parameter("green_elapsed_s_topic").value), self._green_elapsed_cb, 10
        )

        # Publishers
        self._pub_cmd = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
        self._pub_estop = self.create_publisher(
            Bool, str(self.get_parameter("safety_emergency_stop_topic").value), 10
        )
        self._pub_brake_light = self.create_publisher(
            Bool, str(self.get_parameter("brake_light_topic").value), 10
        )

        self.create_timer(0.05, self._tick)  # 20 Hz
        self.logger.info(
            f"vehicle_cmd_gate_node ready | v_max={self._max_speed} m/s | L={self._wheelbase} m | "
            f"delta_max={self._max_wheel_rad} rad (REP-103 + = Left)"
        )

    def _hardware_motion_allows_actuation(self) -> bool:
        now = time.monotonic()
        timeout_s = float(self.get_parameter("hardware_motion_enable_timeout_s").value)
        fail_safe = bool(self.get_parameter("hardware_motion_enable_fail_safe_stop").value)
        motion_ok = (now - self._hw_motion_stamp) <= timeout_s
        if not motion_ok and fail_safe:
            return False
        return bool(self._hw_motion_enable)

    def _hw_motion_enable_cb(self, msg: Bool) -> None:
        prev = bool(self._hw_motion_enable)
        self._hw_motion_enable = bool(msg.data)
        self._hw_motion_stamp = time.monotonic()
        if prev and not self._hw_motion_enable:
            pulse_n = max(1, min(10, int(self.get_parameter("safety_emergency_stop_pulse_count").value)))
            self._safety_estop_pulse_remaining = max(self._safety_estop_pulse_remaining, pulse_n)

    def _autonomy_enable_cb(self, msg: Bool) -> None:
        self._autonomy_enable = bool(msg.data)

    def _green_elapsed_cb(self, msg: Float32) -> None:
        self._green_elapsed_s = float(msg.data)

    def _failsafe_estop_cb(self, msg: Bool) -> None:
        self._failsafe_estop = bool(msg.data)

    def _failsafe_speed_cap_cb(self, msg: Float32) -> None:
        self._failsafe_speed_cap = max(0.0, min(1.0, float(msg.data)))

    def _touch_perception(self) -> None:
        self._perception_stamp = time.monotonic()

    def _estop_cb(self, msg: Bool) -> None:
        new_val = bool(msg.data)
        if new_val and not self._prev_raw_estop:
            pulse_n = max(1, min(10, int(self.get_parameter("safety_emergency_stop_pulse_count").value)))
            self._safety_estop_pulse_remaining = pulse_n
        self._prev_raw_estop = new_val
        self._emergency_stop = new_val
        self._touch_perception()

    def _speed_cap_cb(self, msg: Float32) -> None:
        self._speed_cap = float(msg.data)
        self._touch_perception()

    def _steer_ovr_cb(self, msg: Float32) -> None:
        self._steer_override = float(msg.data)

    def _has_steer_cb(self, msg: Bool) -> None:
        self._has_steer_override = bool(msg.data)

    def _plan_steer_cb(self, msg: Float32) -> None:
        self._plan_steer = float(msg.data)

    def _plan_speed_cb(self, msg: Float32) -> None:
        self._plan_speed = float(msg.data)

    def _lane_steer_cb(self, msg: Float32) -> None:
        self._lane_steer = float(msg.data)
        self._lane_stamp = time.monotonic()

    def _lane_speed_cb(self, msg: Float32) -> None:
        self._lane_speed = float(msg.data)
        self._lane_stamp = time.monotonic()

    def _tick(self) -> None:
        cmd = Twist()
        perception_age = time.monotonic() - self._perception_stamp

        hw_hold = (
            not self._hardware_motion_allows_actuation()
            if bool(self.get_parameter("subscribe_hardware_motion_enable").value)
            else False
        )
        motion_hold = bool(
            self._emergency_stop
            or self._failsafe_estop
            or perception_age > self.PERCEPTION_TIMEOUT_S
            or hw_hold
        )

        autonomy_hold = (
            not bool(self._autonomy_enable)
            if bool(self.get_parameter("subscribe_autonomy_enable").value)
            else False
        )

        if autonomy_hold:
            if self._prev_emergency_active and bool(
                self.get_parameter("publish_safety_emergency_stop_false_on_clear").value
            ):
                self._pub_estop.publish(Bool(data=False))
            self._prev_emergency_active = False
            self._safety_estop_pulse_remaining = 0
            self._last_cmd_speed = 0.0
            return

        if motion_hold:
            if self._failsafe_estop:
                pulse_n = max(1, min(10, int(self.get_parameter("safety_emergency_stop_pulse_count").value)))
                self._safety_estop_pulse_remaining = max(self._safety_estop_pulse_remaining, pulse_n)
            if self._safety_estop_pulse_remaining > 0:
                self._pub_estop.publish(Bool(data=True))
                self._safety_estop_pulse_remaining -= 1

            if bool(self.get_parameter("publish_cmd_vel_in_emergency").value):
                self._pub_cmd.publish(cmd)
            self._pub_brake_light.publish(Bool(data=True))
            self._prev_emergency_active = True
            self._last_cmd_speed = 0.0
            return

        self._safety_estop_pulse_remaining = 0
        if self._prev_emergency_active and bool(
            self.get_parameter("publish_safety_emergency_stop_false_on_clear").value
        ):
            self._pub_estop.publish(Bool(data=False))
        self._prev_emergency_active = False

        lane_ok = False
        if bool(self.get_parameter("use_lane_control").value):
            lane_timeout_s = float(self.get_parameter("lane_timeout_s").value)
            lane_ok = (time.monotonic() - self._lane_stamp) <= lane_timeout_s

        base_speed = self._plan_speed
        base_steer = self._plan_steer
        if lane_ok:
            base_speed = min(base_speed, self._lane_speed)
            base_steer = self._lane_steer

        fs_cap = (
            float(self._failsafe_speed_cap)
            if bool(self.get_parameter("subscribe_failsafe").value)
            else 1.0
        )
        speed_ratio = max(0.0, min(1.0, min(self._speed_cap, fs_cap, base_speed)))

        # DEOS dahili steer_ratio: + = sağ, - = sol
        steer_ratio = self._steer_override if self._has_steer_override else base_steer
        steer_ratio = max(-1.0, min(1.0, steer_ratio))

        # ROS REP-103 dönüşümü (+ = SOL ön tekerlek açısı, radyan)
        target_wheel_rad = -steer_ratio * self._max_wheel_rad
        v_mps = speed_ratio * self._max_speed

        cmd.linear.x = float(v_mps)
        if abs(v_mps) > 0.01:
            # Ters-Ackermann: deos_ros_bridge atan(L * omega / v) hesapladığında tam target_wheel_rad çıkar!
            cmd.angular.z = float((v_mps * math.tan(target_wheel_rad)) / self._wheelbase)
        else:
            cmd.angular.z = float(target_wheel_rad)

        # Otomatik fren lambası: duruşta veya belirgin hız düşüşünde aktif
        braking = (v_mps < 0.05) or ((self._last_cmd_speed - v_mps) > 0.15)
        self._pub_brake_light.publish(Bool(data=bool(braking)))
        self._last_cmd_speed = v_mps

        if self._green_elapsed_s >= 0.0 and v_mps < 0.05:
            if self._green_elapsed_s > 30.0:
                self.logger.warning(f"YESIL_ISIK_GECIKME: {self._green_elapsed_s:.1f}s gecti, arac duruyor!")

        self._pub_cmd.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VehicleCmdGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
