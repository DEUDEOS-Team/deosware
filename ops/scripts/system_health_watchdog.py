#!/usr/bin/env python3
"""
DEOS Autoware System Health Watchdog (runs on Raspberry Pi host).
Monitors the `deos_autonomy` container, the Autoware ROS 2 node graph,
and `deos_ros_bridge` subscriber connectivity on `/deos/control/cmd_vel`.
"""

from dataclasses import dataclass
import json
import os
import subprocess
import time


def sh(cmd: list[str], timeout_s: int = 8) -> tuple[int, str]:
    p = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout_s,
    )
    return p.returncode, p.stdout.strip()


@dataclass(frozen=True)
class HealthSpec:
    critical_nodes: list[str]
    require_bridge_subscriber: bool = False


SPEC = HealthSpec(
    critical_nodes=[
        "/realsense_camera_node",
        "/gnss_driver_node",
        "/sick_multiscan165",
        "/yolo_detector_2d_node",
        "/road_segmentation_node",
        "/licam_fusion_node",
        "/odom_selector_node",
        "/mission_planner_node",
        "/behavior_planner_node",
        "/lane_follower_node",
        "/vehicle_cmd_gate_node",
        "/system_monitor_node",
    ],
    require_bridge_subscriber=False,
)

INTERVAL_S = int(os.environ.get("DEOS_HEALTH_INTERVAL_S", "10"))
FAIL_THRESHOLD = int(os.environ.get("DEOS_HEALTH_FAIL_THRESHOLD", "3"))
REPO_ROOT = os.environ.get("REPO_ROOT", "/opt/deos")


def docker_ps() -> dict[str, str]:
    rc, out = sh(["docker", "ps", "--format", "{{.Names}} {{.Status}}"], timeout_s=5)
    if rc != 0:
        return {}
    result: dict[str, str] = {}
    for line in out.splitlines():
        parts = line.split(" ", 1)
        if len(parts) == 2:
            result[parts[0].strip()] = parts[1].strip()
    return result


def ros_exec(cmd: str, timeout_s: int = 10) -> tuple[int, str]:
    return sh(
        [
            "docker",
            "compose",
            "-f",
            os.path.join(REPO_ROOT, "docker-compose.yml"),
            "exec",
            "-T",
            "deos",
            "bash",
            "-lc",
            "source /opt/ros/jazzy/setup.bash && "
            "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi && "
            f"{cmd}",
        ],
        timeout_s=timeout_s,
    )


def check_nodes() -> tuple[bool, list[str]]:
    rc, out = ros_exec("ros2 node list", timeout_s=10)
    if rc != 0:
        return False, SPEC.critical_nodes
    nodes = {ln.strip() for ln in out.splitlines() if ln.strip()}
    missing = [n for n in SPEC.critical_nodes if n not in nodes]
    return len(missing) == 0, missing


def check_bridge_subscriber() -> bool:
    rc, out = ros_exec("ros2 topic info -v /deos/control/cmd_vel", timeout_s=10)
    if rc != 0:
        return False
    return "/deos_ros_bridge" in out


def log(event: dict) -> None:
    print(json.dumps(event, ensure_ascii=False), flush=True)


def main() -> None:
    fail_count = 0
    while True:
        ts = time.time()
        containers = docker_ps()
        bringup_ok = "deos_autonomy" in containers and "Up" in containers.get("deos_autonomy", "")
        bridge_container_ok = "deos-ros-bridge" in containers and "Up" in containers.get("deos-ros-bridge", "")

        nodes_ok, missing_nodes = check_nodes() if bringup_ok else (False, SPEC.critical_nodes)
        bridge_sub_ok = check_bridge_subscriber() if bringup_ok else False

        critical_ok = bringup_ok and nodes_ok
        if SPEC.require_bridge_subscriber and not bridge_sub_ok:
            critical_ok = False

        if not critical_ok:
            fail_count += 1
        else:
            fail_count = 0

        log({
            "ts": ts,
            "autonomy_container_ok": bringup_ok,
            "bridge_container_ok": bridge_container_ok,
            "nodes_ok": nodes_ok,
            "missing_nodes": missing_nodes,
            "deos_ros_bridge_cmd_vel_subscriber": bridge_sub_ok,
            "fail_count": fail_count,
        })

        if fail_count >= FAIL_THRESHOLD:
            log({"ts": time.time(), "action": "restart_deos_bringup", "reason": "consecutive_failures"})
            sh(["systemctl", "restart", "deos-bringup.service"], timeout_s=15)
            fail_count = 0

        time.sleep(INTERVAL_S)


if __name__ == "__main__":
    main()
