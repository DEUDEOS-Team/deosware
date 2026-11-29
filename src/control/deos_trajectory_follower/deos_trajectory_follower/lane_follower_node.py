from __future__ import annotations

import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, Int8

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger


class LaneFollowerNode(Node):
    """
    DEOS Control: Şerit Merkez Noktası Takip Kontrolcüsü.
    `/deos/perception/lane/center_pts` piksellerinden yumuşatılmış şerit direksiyon
    referansı (`[-1..+1]`, DEOS iç kuralı: `+` = sağ, `-` = sol) ve hız limiti (`[0..1]`) üretir.
    """

    def __init__(self) -> None:
        super().__init__("lane_follower_node")
        self.logger = DeosLogger(self.get_logger(), "lane_follower_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("center_pts_topic", topics["perception_lane_center_pts"])
        self.declare_parameter("lane_steer_topic", topics["lane_steering_ref"])
        self.declare_parameter("lane_speed_topic", topics["lane_speed_limit"])
        self.declare_parameter("camera_w", 640)
        self.declare_parameter("camera_h", 480)
        self.declare_parameter("kp", 0.8)
        self.declare_parameter("steer_alpha", 0.3)
        self.declare_parameter("throttle_alpha", 0.2)
        self.declare_parameter("steer_cmd_mul", 1.0)
        self.declare_parameter("lane_lost_patience_s", 1.0)
        self.declare_parameter("intent_topic", topics["control_intent"])
        self.declare_parameter("use_intent", False)

        self._cam_w = float(self.get_parameter("camera_w").value)
        self._kp = float(self.get_parameter("kp").value)
        self._steer_alpha = float(self.get_parameter("steer_alpha").value)
        self._throttle_alpha = float(self.get_parameter("throttle_alpha").value)

        self._pub_steer = self.create_publisher(
            Float32, str(self.get_parameter("lane_steer_topic").value), 10
        )
        self._pub_speed = self.create_publisher(
            Float32, str(self.get_parameter("lane_speed_topic").value), 10
        )

        self._center_pts: list[tuple[float, float]] = []
        self._last_valid_steer = 0.0
        self._last_valid_throttle = 0.0
        self._last_lane_t = time.perf_counter()

        self._intent_queue: deque[int] = deque()
        if bool(self.get_parameter("use_intent").value):
            self.create_subscription(
                Int8, str(self.get_parameter("intent_topic").value), self._intent_cb, 10
            )

        self.create_subscription(
            Float32MultiArray, str(self.get_parameter("center_pts_topic").value), self._pts_cb, 10
        )
        self.logger.info("lane_follower_node ready")

    def _intent_cb(self, msg: Int8) -> None:
        v = int(msg.data)
        if v in (1, 2):
            self._intent_queue.append(v)
        elif v == 0:
            self._intent_queue.clear()

    def _calculate_commands(self) -> tuple[float, float]:
        now = time.perf_counter()
        if self._center_pts:
            pts = self._center_pts
            target_idx = min(2, len(pts) - 1) if self._intent_queue else min(len(pts) // 2 + 2, len(pts) - 1)
            target_x, _ = pts[target_idx]
            center_camera_x = self._cam_w / 2.0
            error = (float(target_x) - center_camera_x) / center_camera_x

            raw_steer = float(np.clip(self._kp * error, -1.0, 1.0))
            raw_throttle = 0.5 if abs(raw_steer) < 0.2 else 0.35

            steer = (self._steer_alpha * raw_steer) + ((1.0 - self._steer_alpha) * self._last_valid_steer)
            throttle = (self._throttle_alpha * raw_throttle) + (
                (1.0 - self._throttle_alpha) * self._last_valid_throttle
            )
            steer = float(np.clip(steer * float(self.get_parameter("steer_cmd_mul").value), -1.0, 1.0))

            self._last_valid_steer = steer
            self._last_valid_throttle = throttle
            self._last_lane_t = now
            return steer, throttle

        patience = float(self.get_parameter("lane_lost_patience_s").value)
        if (now - self._last_lane_t) < patience:
            return self._last_valid_steer, self._last_valid_throttle * 0.8
        return 0.0, 0.0

    def _pts_cb(self, msg: Float32MultiArray) -> None:
        pts_data = list(msg.data)
        self._center_pts = (
            [(pts_data[i], pts_data[i + 1]) for i in range(0, len(pts_data) - 1, 2)] if pts_data else []
        )
        steer, throttle = self._calculate_commands()
        self._pub_steer.publish(Float32(data=float(steer)))
        self._pub_speed.publish(Float32(data=float(throttle)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneFollowerNode()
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
