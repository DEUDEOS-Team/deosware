#!/usr/bin/env bash
# DEOS Autoware Stack Container Entrypoint
set -eo pipefail

source /opt/ros/jazzy/setup.bash
cd /ros2_ws

source /ros2_ws/ops/scripts/configure_dds_env.sh

if [ ! -f /ros2_ws/install/setup.bash ]; then
    echo "[deos] install/ bulunamadi, colcon build calistiriliyor..."
    colcon build
fi

source /ros2_ws/install/setup.bash

bash /ros2_ws/ops/scripts/preflight_check.sh

python3 /ros2_ws/ops/scripts/web_camera_streamer.py &

mkdir -p /ros2_ws/logs/ros_console
CONSOLE_LOG="/ros2_ws/logs/ros_console/$(date +%Y-%m-%d_%H-%M-%S).log"

exec ros2 launch deos_bringup deos_system.launch.py 2>&1 | tee "$CONSOLE_LOG"
