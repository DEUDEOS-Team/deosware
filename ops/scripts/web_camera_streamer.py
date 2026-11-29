#!/usr/bin/env python3
"""
DEOS Web Camera Streamer (MJPEG HTTP Server on :8080/stream).
Runs inside the `deos_autonomy` container.
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import threading
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

TOPIC = os.environ.get("DEOS_CAM_TOPIC", "/deos/sensors/camera/color/image_raw")
PORT = int(os.environ.get("DEOS_CAM_PORT", "8080"))
FPS = int(os.environ.get("DEOS_CAM_FPS", "25"))
QUALITY = int(os.environ.get("DEOS_CAM_QUALITY", "75"))

_latest_jpg: bytes = b""
_lock = threading.Lock()


class CameraSubscriberNode(Node):
    def __init__(self) -> None:
        super().__init__("deos_web_camera_streamer")
        self._bridge = CvBridge()
        self._min_interval = 1.0 / max(1, FPS)
        self._last_t = 0.0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, TOPIC, self._cb, qos)
        self.get_logger().info(f"Subscribed to {TOPIC}, serving MJPEG on :{PORT}/stream")

    def _cb(self, msg: Image) -> None:
        global _latest_jpg
        now = time.monotonic()
        if now - self._last_t < self._min_interval:
            return
        self._last_t = now
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
            if ok:
                with _lock:
                    _latest_jpg = bytes(buf)
        except Exception as exc:
            self.get_logger().warning(f"Frame encode error: {exc}")


class MjpegHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args) -> None:
        pass

    def do_GET(self) -> None:
        if self.path.startswith("/stream"):
            self._stream()
        elif self.path.startswith("/snapshot"):
            self._snapshot()
        elif self.path == "/health":
            body = b"OK"
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    def _stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        interval = 1.0 / max(1, FPS)
        try:
            while True:
                with _lock:
                    jpg = _latest_jpg
                if jpg:
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                    )
                    self.wfile.flush()
                time.sleep(interval)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def _snapshot(self) -> None:
        with _lock:
            jpg = _latest_jpg
        if not jpg:
            self.send_response(503)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpg)))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(jpg)


def main() -> None:
    rclpy.init()
    node = CameraSubscriberNode()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), MjpegHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
