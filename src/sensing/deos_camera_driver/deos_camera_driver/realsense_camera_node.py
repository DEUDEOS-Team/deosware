from __future__ import annotations

import numpy as np
import pyrealsense2 as rs
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger


class RealSenseCameraNode(Node):
    """
    DEOS Sensing: Intel RealSense D415 Kamera Sürücüsü.

    Not: 3B nesne konumlandırma C++ `licam_fusion` tarafından doğrudan 3B LiDAR + 2B YOLO
    ile yapıldığı için `enable_depth` varsayılan olarak False tutulur (USB 3.0 bant genişliği
    ve Pi 5 üzerinde 30 Hz `rs.align` CPU yükünden tasarruf sağlar).
    """

    def __init__(self) -> None:
        super().__init__("realsense_camera_node")
        self.logger = DeosLogger(self.get_logger(), "realsense_camera_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("rgb_topic", topics["sensors_camera_color"])
        self.declare_parameter("depth_topic", topics["sensors_camera_depth"])
        self.declare_parameter("color_info_topic", topics["sensors_camera_color_info"])
        self.declare_parameter("depth_info_topic", topics["sensors_camera_depth_info"])
        self.declare_parameter("frame_width", 640)
        self.declare_parameter("frame_height", 480)
        self.declare_parameter("fps", 30)
        self.declare_parameter("enable_depth", False)
        self.declare_parameter("color_frame_id", "camera_color_frame")
        self.declare_parameter("depth_frame_id", "camera_depth_frame")

        rgb_topic = str(self.get_parameter("rgb_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        width = int(self.get_parameter("frame_width").value)
        height = int(self.get_parameter("frame_height").value)
        fps = int(self.get_parameter("fps").value)
        self._enable_depth = bool(self.get_parameter("enable_depth").value)
        self._color_frame_id = str(self.get_parameter("color_frame_id").value)
        self._depth_frame_id = str(self.get_parameter("depth_frame_id").value)

        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        if self._enable_depth:
            self.config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

        self._active = False
        self.align = None
        self.color_intrinsics = None
        self.depth_intrinsics = None

        try:
            profile = self.pipeline.start(self.config)
            color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
            self.color_intrinsics = color_profile.get_intrinsics()
            if self._enable_depth:
                depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
                self.depth_intrinsics = depth_profile.get_intrinsics()
                self.align = rs.align(rs.stream.color)
            self._active = True
        except Exception as exc:
            self.logger.error(f"Failed to start RealSense D415: {exc}")
            return

        self.rgb_pub = self.create_publisher(Image, rgb_topic, 10)
        self.color_info_pub = self.create_publisher(
            CameraInfo, str(self.get_parameter("color_info_topic").value), 10
        )
        self.depth_pub = (
            self.create_publisher(Image, depth_topic, 10) if self._enable_depth else None
        )
        self.depth_info_pub = (
            self.create_publisher(
                CameraInfo, str(self.get_parameter("depth_info_topic").value), 10
            )
            if self._enable_depth
            else None
        )

        self.bridge = CvBridge()
        self._color_info_template = self._build_camera_info_template(
            self.color_intrinsics, self._color_frame_id
        )
        self._depth_info_template = (
            self._build_camera_info_template(self.depth_intrinsics, self._depth_frame_id)
            if self._enable_depth and self.depth_intrinsics is not None
            else None
        )

        self.timer = self.create_timer(1.0 / max(1, fps), self.capture_frame)
        self.logger.info(
            f"realsense_camera_node ready | {width}x{height}@{fps}Hz | depth={self._enable_depth} | rgb={rgb_topic}"
        )

    def capture_frame(self) -> None:
        if not self._active:
            return
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=200)
            if self._enable_depth and self.align is not None:
                frames = self.align.process(frames)

            color_frame = frames.get_color_frame()
            if not color_frame:
                return

            timestamp = self.get_clock().now().to_msg()
            color_image = np.asanyarray(color_frame.get_data())

            color_msg = self.bridge.cv2_to_imgmsg(color_image, encoding="bgr8")
            color_msg.header.stamp = timestamp
            color_msg.header.frame_id = self._color_frame_id
            self.rgb_pub.publish(color_msg)

            self._color_info_template.header.stamp = timestamp
            self.color_info_pub.publish(self._color_info_template)

            if self._enable_depth and self.depth_pub is not None and self.depth_info_pub is not None:
                depth_frame = frames.get_depth_frame()
                if depth_frame:
                    depth_uint16 = np.asanyarray(depth_frame.get_data()).astype(np.uint16)
                    depth_msg = Image()
                    depth_msg.header.stamp = timestamp
                    depth_msg.header.frame_id = self._depth_frame_id
                    depth_msg.height = int(depth_uint16.shape[0])
                    depth_msg.width = int(depth_uint16.shape[1])
                    depth_msg.encoding = "16UC1"
                    depth_msg.is_bigendian = False
                    depth_msg.step = depth_msg.width * 2
                    depth_msg.data = depth_uint16.tobytes()
                    self.depth_pub.publish(depth_msg)

                    if self._depth_info_template is not None:
                        self._depth_info_template.header.stamp = timestamp
                        self.depth_info_pub.publish(self._depth_info_template)
        except Exception as exc:
            self.logger.error(f"Camera capture error: {exc}")

    @staticmethod
    def _build_camera_info_template(intrinsics, frame_id: str) -> CameraInfo:
        info = CameraInfo()
        info.header.frame_id = frame_id
        info.width = int(intrinsics.width)
        info.height = int(intrinsics.height)
        info.distortion_model = "plumb_bob"
        info.d = [float(c) for c in intrinsics.coeffs]
        info.k = [
            float(intrinsics.fx), 0.0, float(intrinsics.ppx),
            0.0, float(intrinsics.fy), float(intrinsics.ppy),
            0.0, 0.0, 1.0,
        ]
        info.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ]
        info.p = [
            float(intrinsics.fx), 0.0, float(intrinsics.ppx), 0.0,
            0.0, float(intrinsics.fy), float(intrinsics.ppy), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return info

    def destroy_node(self) -> None:
        if self._active:
            try:
                self.pipeline.stop()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RealSenseCameraNode()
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
