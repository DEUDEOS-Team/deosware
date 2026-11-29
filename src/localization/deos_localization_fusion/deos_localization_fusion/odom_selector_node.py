from __future__ import annotations

import time
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger


class OdomSelectorNode(Node):
    """
    DEOS Localization Level-3 Arbitrator:
      - LiDAR NDT/ICP odometrisi (`/deos/localization/odom/icp`) tazeyse (`<= icp_timeout_s`) onu seçer.
      - Taze değilse GNSS + STM32 IMU + Tekerlek Hızı EKF odometrisine (`/deos/localization/odom/ekf`) düşer.
      - Seçilen odometriyi 50 Hz'de `/deos/localization/odom/final` olarak yayınlar.
    """

    def __init__(self) -> None:
        super().__init__("odom_selector_node")
        self.logger = DeosLogger(self.get_logger(), "odom_selector_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("ekf_odom_topic", topics["localization_odom_ekf"])
        self.declare_parameter("icp_odom_topic", topics["localization_odom_icp"])
        self.declare_parameter("out_topic", topics["localization_odom_final"])
        self.declare_parameter("icp_timeout_s", 0.25)

        self._ekf: Odometry | None = None
        self._icp: Odometry | None = None
        self._ekf_stamp: float = 0.0
        self._icp_stamp: float = 0.0

        self.create_subscription(
            Odometry, str(self.get_parameter("ekf_odom_topic").value), self._ekf_cb, 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("icp_odom_topic").value), self._icp_cb, 10
        )
        self._pub = self.create_publisher(
            Odometry, str(self.get_parameter("out_topic").value), 10
        )

        self.create_timer(0.02, self._tick)  # 50 Hz
        self.logger.info(
            "odom_selector_node ready — "
            f"ekf={self.get_parameter('ekf_odom_topic').value}, "
            f"icp={self.get_parameter('icp_odom_topic').value} -> "
            f"out={self.get_parameter('out_topic').value}"
        )

    def _ekf_cb(self, msg: Odometry) -> None:
        self._ekf = msg
        self._ekf_stamp = time.monotonic()

    def _icp_cb(self, msg: Odometry) -> None:
        self._icp = msg
        self._icp_stamp = time.monotonic()

    def _tick(self) -> None:
        now = time.monotonic()
        icp_to = float(self.get_parameter("icp_timeout_s").value)
        icp_fresh = self._icp is not None and (now - self._icp_stamp) <= icp_to
        msg = self._icp if icp_fresh else self._ekf
        if msg is None:
            return
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomSelectorNode()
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
