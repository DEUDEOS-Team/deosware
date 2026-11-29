from __future__ import annotations

import math
from typing import Any

from geometry_msgs.msg import Twist

from deos_system_monitor.safety_types import ControlStatus


def twist_to_command_dict(
    twist: Twist,
    max_speed_mps: float,
    max_wheel_angle_rad: float,
    wheelbase_m: float = 1.65,
) -> dict[str, float]:
    """
    Map REP-103 Ackermann /cmd_vel command to normalized throttle/brake/steering ratios.

    Recovers front road-wheel angle delta = atan(omega * L / v) when |v| > 0.02 m/s
    so high-speed yaw rates do not trigger false steering saturation alarms.
    """
    if max_speed_mps <= 0.0:
        max_speed_mps = 1.0
    if max_wheel_angle_rad <= 0.0:
        max_wheel_angle_rad = 0.60
    if wheelbase_m <= 0.0:
        wheelbase_m = 1.65

    lin = float(twist.linear.x)
    ang = float(twist.angular.z)
    if not math.isfinite(lin) or not math.isfinite(ang):
        return {"throttle": 0.0, "brake": 1.0, "steering": 2.0}

    throttle = max(0.0, min(1.5, lin / max_speed_mps)) if lin >= 0.0 else 0.0
    brake = max(0.0, min(1.5, (-lin) / max_speed_mps)) if lin < 0.0 else 0.0

    if abs(lin) > 0.02:
        wheel_rad = math.atan((ang * wheelbase_m) / lin)
    else:
        wheel_rad = ang

    steering = wheel_rad / max_wheel_angle_rad
    return {"throttle": throttle, "brake": brake, "steering": steering}


def evaluate_control(
    control_command: dict[str, float],
    feedback: dict[str, float],
    cfg: dict[str, Any],
    last_error: float,
) -> tuple[ControlStatus, float]:
    """
    Evaluate normalized control command and actuator speed tracking error.
    Returns (status, new_last_error).
    """
    reasons: list[str] = []
    risk = "SAFE"
    control_enabled = True

    steering = abs(float(control_command.get("steering", 0.0)))
    if steering > float(cfg["max_steering_angle"]):
        risk = "CRITICAL"
        control_enabled = False
        reasons.append(f"Steering saturation: {steering:.3f}")

    throttle = float(control_command.get("throttle", 0.0))
    brake = float(control_command.get("brake", 0.0))

    if throttle > float(cfg["max_throttle"]):
        risk = _upgrade(risk, "WARNING")
        reasons.append("Throttle too high")

    if brake > float(cfg["max_brake"]):
        risk = "CRITICAL"
        control_enabled = False
        reasons.append("Brake saturation")

    error = float(feedback.get("tracking_error", 0.0))
    if abs(error) > float(cfg["allowed_error_threshold"]):
        risk = _upgrade(risk, "WARNING")
        reasons.append(f"High tracking error: {error:.3f}")

    error_delta = abs(error - last_error)
    if error_delta > 2.5:
        risk = "CRITICAL"
        control_enabled = False
        reasons.append("PID instability (error jump)")

    is_healthy = control_enabled
    return (
        ControlStatus(
            is_healthy=is_healthy,
            risk_level=risk,
            reason=" | ".join(reasons) if reasons else "OK",
            control_enabled=control_enabled,
        ),
        error,
    )


def _upgrade(current: str, new: str) -> str:
    order = ["SAFE", "WARNING", "CRITICAL"]
    return new if order.index(new) > order.index(current) else current
