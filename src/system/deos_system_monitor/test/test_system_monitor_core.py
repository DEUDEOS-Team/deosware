import math

from geometry_msgs.msg import Twist

from deos_system_monitor.control_evaluator import evaluate_control, twist_to_command_dict
from deos_system_monitor.decision_engine_core import FailSafeDecisionCore
from deos_system_monitor.fsm import SystemState
from deos_system_monitor.safety_types import Health, PlanStatus


def test_ackermann_twist_recovers_exact_steering_ratio() -> None:
    wheelbase = 1.65
    max_wheel = 0.60
    speed = 3.0
    steer_ratio = 0.8
    delta = -steer_ratio * max_wheel
    omega = speed * math.tan(delta) / wheelbase

    t = Twist()
    t.linear.x = speed
    t.angular.z = omega
    cmd = twist_to_command_dict(t, max_speed_mps=3.0, max_wheel_angle_rad=max_wheel, wheelbase_m=wheelbase)
    assert math.isclose(abs(cmd["steering"]), steer_ratio, rel_tol=1e-4)

    status, _ = evaluate_control(
        cmd,
        {"tracking_error": 0.1},
        {
            "max_steering_angle": 1.05,
            "max_throttle": 1.05,
            "max_brake": 1.05,
            "allowed_error_threshold": 1.5,
        },
        0.05,
    )
    assert status.is_healthy
    assert status.risk_level == "SAFE"


def test_fsm_latches_emergency_stop_until_manual_reset() -> None:
    core = FailSafeDecisionCore()
    crit_sensor = Health("sensors", 0.1, False, "CRITICAL", "Kamera Timeout | Lidar Timeout")
    ok_perc = Health("perception", 1.0, True, "OK", "OK")
    ok_plan = PlanStatus(True, "SAFE", "OK")

    cmd = core.evaluate(crit_sensor, ok_perc, ok_plan, None)
    assert cmd.action == "EMERGENCY_STOP"
    assert core.fsm.get_state() == SystemState.EMERGENCY_STOP

    ok_sensor = Health("sensors", 1.0, True, "OK", "OK")
    cmd2 = core.evaluate(ok_sensor, ok_perc, ok_plan, None)
    assert cmd2.action == "EMERGENCY_STOP"

    core.fsm.manual_reset()
    cmd3 = core.evaluate(ok_sensor, ok_perc, ok_plan, None)
    assert cmd3.action == "NORMAL"
