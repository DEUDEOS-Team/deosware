from __future__ import annotations

import pynmea2
import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.logger import DeosLogger


class GnssDriverNode(Node):
    """
    DEOS Sensing: Quectel L86 EVB Seri NMEA GNSS Sürücüsü.
    HDOP tabanlı pozisyon kovaryansı üreterek `navsat_transform_node` ve EKF füzyonunu besler.
    (Not: Araç IMU verisi seri porttan değil, `deos_ros_bridge` üzerinden STM32 VCU'dan alınır.)
    """

    def __init__(self) -> None:
        super().__init__("gnss_driver_node")
        self.logger = DeosLogger(self.get_logger(), "gnss_driver_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("frame_id", "gps_link")
        self.declare_parameter("gps_fix_topic", topics["sensors_gps_fix"])
        self.declare_parameter("base_uere_m", 1.8)

        port = str(self.get_parameter("port").value)
        baudrate = int(self.get_parameter("baudrate").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.base_uere = float(self.get_parameter("base_uere_m").value)
        self._last_hdop = 1.2

        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.05)
            self.logger.info(f"GNSS connected on {port} @ {baudrate} baud")
        except Exception as exc:
            self.logger.error(f"Failed to open GNSS port {port}: {exc}")
            self.ser = None
            return

        self.publisher_ = self.create_publisher(
            NavSatFix, str(self.get_parameter("gps_fix_topic").value), 10
        )
        self.timer = self.create_timer(0.05, self.timer_callback)  # Drain NMEA lines promptly

    def timer_callback(self) -> None:
        if self.ser is None or not self.ser.is_open:
            return

        try:
            for _ in range(8):
                raw = self.ser.readline()
                if not raw:
                    break
                line = raw.decode("utf-8", errors="ignore").strip()
                if not line.startswith("$"):
                    continue

                try:
                    msg = pynmea2.parse(line)
                except Exception:
                    continue

                if not isinstance(msg, (pynmea2.GGA, pynmea2.RMC)):
                    continue

                if hasattr(msg, "status") and getattr(msg, "status") == "V":
                    continue
                if hasattr(msg, "gps_qual") and str(getattr(msg, "gps_qual")) == "0":
                    continue

                if hasattr(msg, "horizontal_dil") and msg.horizontal_dil:
                    try:
                        self._last_hdop = max(0.5, float(msg.horizontal_dil))
                    except ValueError:
                        pass

                if getattr(msg, "latitude", None) and getattr(msg, "longitude", None):
                    lat = float(msg.latitude)
                    lon = float(msg.longitude)
                    alt = float(msg.altitude) if getattr(msg, "altitude", None) else 0.0

                    sigma_xy = max(0.5, self._last_hdop * self.base_uere)
                    var_xy = sigma_xy * sigma_xy
                    var_z = var_xy * 4.0

                    nav_msg = NavSatFix()
                    nav_msg.header.stamp = self.get_clock().now().to_msg()
                    nav_msg.header.frame_id = self.frame_id
                    nav_msg.latitude = lat
                    nav_msg.longitude = lon
                    nav_msg.altitude = alt
                    nav_msg.status.status = NavSatStatus.STATUS_FIX
                    nav_msg.status.service = NavSatStatus.SERVICE_GPS
                    nav_msg.position_covariance = [
                        var_xy, 0.0,    0.0,
                        0.0,    var_xy, 0.0,
                        0.0,    0.0,    var_z,
                    ]
                    nav_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
                    self.publisher_.publish(nav_msg)
        except Exception as exc:
            self.logger.error(f"GNSS read/parse error: {exc}")

    def destroy_node(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GnssDriverNode()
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
