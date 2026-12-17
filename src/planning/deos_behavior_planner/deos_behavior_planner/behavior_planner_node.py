from __future__ import annotations

"""
behavior_planner_node — 3B `licam_fusion` Beslemeli Davranış, Hız ve Aydınlatma Planlayıcısı.

Temel Yenilikler:
  1) Birincil 3B algı girdisi olarak doğrudan C++ `licam_fusion` çıktısını
     (`/deos/perception/detections_3d`, `base_link` çerçevesinde metrik X ileri, Y sol) tüketir.
  2) Yüksekte asılı trafik ışıkları veya ince direkli levhalar LiDAR dikey görüş alanının
     üstünde kalırsa kaçırmamak için `/deos/perception/stereo/detections_2d` üzerinden
     yalnızca eşleşmemiş levha/ışıklar için geometrik mesafe yedeği uygular.
  3) Şerit sınırlarını (`LaneBounds`) doğrudan `road_segmentation_node` tarafından yayınlanan
     `/deos/perception/lane/bounds` (`[left_y_m, right_y_m]`) topic'inden alır; statik/dinamik
     engel kaçınma ve şerit ihlali sayacı kesintisiz çalışır.
  4) `deos_ros_bridge` üzerinden gelen gerçek araç hızını (`/deos/vehicle/state/speed`)
     `TrafficLightLogic` (sarı ışık dur/geç kararı) ve `LaneViolationTracker` içine aktarır.
  5) Tünelde far (`headlight`), kaçınma ve kavşaklarda sağ/sol sinyal (`signals/left|right`)
     ve acil duruş / park bitişinde dörtlü flaşör (`signals/hazard`) komutlarını üretir.
"""

import json
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String
from vision_msgs.msg import Detection2DArray, Detection3DArray

from deos_algorithms.decision_arbiter import (
    Candidate,
    DecisionArbiter,
    LaneBounds,
    ReasonCode,
    lane_contains_lateral,
)
from deos_algorithms.lane_violation import LaneViolationTracker, wheels_outside_lane
from deos_algorithms.obstacle_logic import ObstacleLogic
from deos_algorithms.parking_logic import ParkingLogic
from deos_algorithms.perception_fusion import fuse, parking_detections_from_signs
from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_algorithms.sensors.types import ImuSample, LidarObstacle, StereoBbox
from deos_algorithms.slalom_logic import SlalomLogic
from deos_algorithms.traffic_light_logic import LightColor, TrafficLightLogic, classify_color as parse_light_color
from deos_algorithms.traffic_sign_logic import IMMEDIATE_ACTION, INFRASTRUCTURE, PARKING_RELATED, TURN_RESTRICTION, SignClass, TrafficSignLogic
is_traffic_sign = lambda n: bool(n) and n.strip().lower() in (IMMEDIATE_ACTION|TURN_RESTRICTION|PARKING_RELATED|INFRASTRUCTURE)
from deos_logging.logger import DeosLogger


class BehaviorPlannerNode(Node):
    DET3D_TIMEOUT_S = 0.5
    DET2D_TIMEOUT_S = 0.5
    LANE_BOUNDS_TIMEOUT_S = 0.5

    def __init__(self) -> None:
        super().__init__("behavior_planner_node")
        self.logger = DeosLogger(self.get_logger(), "behavior_planner_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))

        self.declare_parameter("detections_3d_topic", topics["perception_detections_3d"])
        self.declare_parameter("detections_2d_topic", topics["perception_detections_2d"])
        self.declare_parameter("lane_bounds_topic", topics["perception_lane_bounds"])
        self.declare_parameter("imu_topic", topics["sensors_imu"])
        self.declare_parameter("vehicle_speed_topic", topics["vehicle_state_speed"])
        self.declare_parameter("planning_park_mode_topic", topics["planning_park_mode"])
        self.declare_parameter("planning_in_tunnel_topic", topics["planning_in_tunnel"])

        self.declare_parameter("hardware_motion_enable_topic", topics["hardware_motion_enable"])
        self.declare_parameter("hardware_motion_enable_timeout_s", 0.5)
        self.declare_parameter("hardware_motion_enable_fail_safe_stop", True)
        self.declare_parameter("autonomy_enable_topic", topics["hardware_autonomy_enable"])
        self.declare_parameter("require_autonomy_enable", True)

        self.declare_parameter("fail_safe_stop_on_all_sensors_lost", True)
        self.declare_parameter("perception_missing_speed_cap", 0.25)
        self.declare_parameter("require_lane_bounds_for_avoidance", True)
        self.declare_parameter("lane_bounds_margin_m", 0.25)
        self.declare_parameter("publish_decision_debug", True)

        self.declare_parameter("publish_lane_violation", True)
        self.declare_parameter("vehicle_half_width_m", 0.75)
        self.declare_parameter("lane_violation_bucket_s", 10.0)

        self.declare_parameter("focal_length_px", 600.0)
        self.declare_parameter("image_width_px", 640.0)

        self.declare_parameter("traffic_light_red_emergency_m", 3.0)
        self.declare_parameter("traffic_light_red_hard_m", 8.0)
        self.declare_parameter("traffic_light_red_soft_m", 15.0)
        self.declare_parameter("traffic_light_red_hard_speed_ratio", 0.5)
        self.declare_parameter("traffic_light_red_soft_speed_ratio", 0.8)
        self.declare_parameter("traffic_light_red_unknown_must_stop", True)

        # Output Topics
        self.declare_parameter("out_emergency_stop_topic", topics["perception_fusion_emergency_stop"])
        self.declare_parameter("out_speed_cap_topic", topics["perception_fusion_speed_cap"])
        self.declare_parameter("out_steering_override_topic", topics["perception_fusion_steering_override"])
        self.declare_parameter("out_has_steering_override_topic", topics["perception_fusion_has_steering_override"])
        self.declare_parameter("out_park_complete_topic", topics["perception_fusion_park_complete"])
        self.declare_parameter("out_turn_permissions_topic", topics["perception_fusion_turn_permissions"])
        self.declare_parameter("out_decision_debug_topic", topics["perception_fusion_decision_debug"])
        self.declare_parameter("out_green_elapsed_s_topic", topics["perception_fusion_green_elapsed_s"])
        self.declare_parameter("safety_lane_violation_topic", topics["safety_lane_violation"])
        self.declare_parameter("safety_lane_violation_count_topic", topics["safety_lane_violation_count"])
        self.declare_parameter("safety_lane_violation_seconds_topic", topics["safety_lane_violation_seconds"])

        # Lighting & Signal Topics (Forwarded directly to deos_ros_bridge)
        self.declare_parameter("headlight_topic", topics["actuators_lights_headlight"])
        self.declare_parameter("signal_left_topic", topics["actuators_signals_left"])
        self.declare_parameter("signal_right_topic", topics["actuators_signals_right"])
        self.declare_parameter("signal_hazard_topic", topics["actuators_signals_hazard"])

        self._sign = TrafficSignLogic()
        self._light = TrafficLightLogic(
            red_emergency_m=float(self.get_parameter("traffic_light_red_emergency_m").value),
            red_hard_m=float(self.get_parameter("traffic_light_red_hard_m").value),
            red_soft_m=float(self.get_parameter("traffic_light_red_soft_m").value),
            red_hard_speed_ratio=float(self.get_parameter("traffic_light_red_hard_speed_ratio").value),
            red_soft_speed_ratio=float(self.get_parameter("traffic_light_red_soft_speed_ratio").value),
            red_unknown_must_stop=bool(self.get_parameter("traffic_light_red_unknown_must_stop").value),
        )
        self._obstacle = ObstacleLogic()
        self._slalom = SlalomLogic()
        self._parking = ParkingLogic()
        self._arbiter = DecisionArbiter()
        self._lane_violation = LaneViolationTracker()

        self._fused_stereo_items: list[StereoBbox] = []
        self._fused_lidar_items: list[LidarObstacle] = []
        self._det3d_classes_present: set[str] = set()
        self._fallback_2d_items: list[StereoBbox] = []

        self._det3d_stamp = 0.0
        self._det2d_stamp = 0.0
        self._lane_bounds_stamp = 0.0
        self._lane_bounds: Optional[LaneBounds] = None
        self._imu: Optional[ImuSample] = None
        self._vehicle_speed_mps: Optional[float] = None

        self._motion_enable = False
        self._motion_enable_stamp = 0.0
        self._reset_requested = False
        self._autonomy_enable = True
        self._park_mode = False
        self._plan_in_tunnel = False

        # Subscriptions
        self.create_subscription(
            Detection3DArray, str(self.get_parameter("detections_3d_topic").value), self._det3d_cb, 10
        )
        self.create_subscription(
            Detection2DArray, str(self.get_parameter("detections_2d_topic").value), self._det2d_cb, 10
        )
        self.create_subscription(
            Float32MultiArray, str(self.get_parameter("lane_bounds_topic").value), self._lane_bounds_cb, 10
        )
        self.create_subscription(Imu, str(self.get_parameter("imu_topic").value), self._imu_cb, 20)
        self.create_subscription(
            Float32, str(self.get_parameter("vehicle_speed_topic").value), self._speed_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("planning_park_mode_topic").value), self._park_mode_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("planning_in_tunnel_topic").value), self._in_tunnel_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("hardware_motion_enable_topic").value), self._motion_enable_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("autonomy_enable_topic").value), self._autonomy_cb, 10
        )

        # Publishers
        self._pub_estop = self.create_publisher(
            Bool, str(self.get_parameter("out_emergency_stop_topic").value), 10
        )
        self._pub_speed = self.create_publisher(
            Float32, str(self.get_parameter("out_speed_cap_topic").value), 10
        )
        self._pub_steer = self.create_publisher(
            Float32, str(self.get_parameter("out_steering_override_topic").value), 10
        )
        self._pub_has_steer = self.create_publisher(
            Bool, str(self.get_parameter("out_has_steering_override_topic").value), 10
        )
        self._pub_park_complete = self.create_publisher(
            Bool, str(self.get_parameter("out_park_complete_topic").value), 10
        )
        self._pub_turn_permissions = self.create_publisher(
            String, str(self.get_parameter("out_turn_permissions_topic").value), 10
        )
        self._pub_decision_debug = self.create_publisher(
            String, str(self.get_parameter("out_decision_debug_topic").value), 10
        )
        self._pub_green_elapsed = self.create_publisher(
            Float32, str(self.get_parameter("out_green_elapsed_s_topic").value), 10
        )
        self._pub_lane_violation = self.create_publisher(
            Bool, str(self.get_parameter("safety_lane_violation_topic").value), 10
        )
        self._pub_lane_violation_count = self.create_publisher(
            Int32, str(self.get_parameter("safety_lane_violation_count_topic").value), 10
        )
        self._pub_lane_violation_seconds = self.create_publisher(
            Float32, str(self.get_parameter("safety_lane_violation_seconds_topic").value), 10
        )

        # Lighting & Signals Publishers
        self._pub_headlight = self.create_publisher(
            Bool, str(self.get_parameter("headlight_topic").value), 10
        )
        self._pub_sig_left = self.create_publisher(
            Bool, str(self.get_parameter("signal_left_topic").value), 10
        )
        self._pub_sig_right = self.create_publisher(
            Bool, str(self.get_parameter("signal_right_topic").value), 10
        )
        self._pub_sig_hazard = self.create_publisher(
            Bool, str(self.get_parameter("signal_hazard_topic").value), 10
        )

        self.create_timer(0.05, self._tick)  # 20 Hz
        self.logger.info("behavior_planner_node ready — consuming 3D detections from licam_fusion")

    def _motion_enable_cb(self, msg: Bool) -> None:
        new_val = bool(msg.data)
        if new_val and not self._motion_enable:
            self._reset_requested = True
        self._motion_enable = new_val
        self._motion_enable_stamp = time.monotonic()

    def _autonomy_cb(self, msg: Bool) -> None:
        self._autonomy_enable = bool(msg.data)

    def _park_mode_cb(self, msg: Bool) -> None:
        self._park_mode = bool(msg.data)

    def _in_tunnel_cb(self, msg: Bool) -> None:
        self._plan_in_tunnel = bool(msg.data)

    def _speed_cb(self, msg: Float32) -> None:
        self._vehicle_speed_mps = float(msg.data)

    def _lane_bounds_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 2:
            margin = float(self.get_parameter("lane_bounds_margin_m").value)
            lb = LaneBounds(left_y_m=float(msg.data[0]), right_y_m=float(msg.data[1]), margin_m=margin)
            if lb.is_valid:
                self._lane_bounds = lb
                self._lane_bounds_stamp = time.monotonic()

    def _det3d_cb(self, msg: Detection3DArray) -> None:
        """
        `licam_fusion` çıktısını (`base_link`: +X ileri, +Y sol, +Z yukarı) işler.
        Hem levha/ışık (`StereoBbox`) hem de metrik 3B engeller (`LidarObstacle`) doğrudan buradan beslenir!
        """
        stereo_items: list[StereoBbox] = []
        lidar_items: list[LidarObstacle] = []
        seen_classes: set[str] = set()

        for det in msg.detections:
            cls_name = str(det.id).strip()
            score = 0.8
            if det.results:
                if not cls_name:
                    cls_name = str(det.results[0].hypothesis.class_id).strip()
                score = float(det.results[0].hypothesis.score)
            if not cls_name:
                continue

            # base_link çerçevesinde x = ileri mesafe (m), y = sol yanal konum (m)
            dist_m = float(det.bbox.center.position.x)
            lat_m = float(det.bbox.center.position.y)
            if dist_m <= 0.1:
                continue

            seen_classes.add(cls_name)
            # Sentetik piksel kutusu (ParkingLogic / debug uyumluluğu için)
            fake_bbox = (280.0, 200.0, 360.0, 280.0)

            if is_traffic_sign(cls_name) or parse_light_color(cls_name) is not None:
                stereo_items.append(
                    StereoBbox(
                        class_name=cls_name,
                        confidence=score,
                        bbox_px=fake_bbox,
                        distance_m=dist_m,
                        lateral_m=lat_m,
                    )
                )
            elif cls_name == "pedestrian":
                # ObstacleLogic dinamik yaya takibini stereo_obstacle_dets + lidar ile yürütür
                stereo_items.append(
                    StereoBbox(
                        class_name="pedestrian",
                        confidence=score,
                        bbox_px=fake_bbox,
                        distance_m=dist_m,
                        lateral_m=lat_m,
                    )
                )
                lidar_items.append(
                    LidarObstacle(
                        kind="pedestrian",
                        confidence=score,
                        distance_m=dist_m,
                        lateral_m=lat_m,
                        bbox_px=fake_bbox,
                    )
                )
            else:
                kind = cls_name if cls_name in {"cone", "barrier", "vehicle"} else "unknown"
                # ObstacleLogic statik engeller için cone/barrier/unknown bekler (araç engeli -> barrier)
                obs_kind = "barrier" if kind == "vehicle" else kind
                lidar_items.append(
                    LidarObstacle(
                        kind=obs_kind,
                        confidence=score,
                        distance_m=dist_m,
                        lateral_m=lat_m,
                        bbox_px=fake_bbox,
                    )
                )

        self._fused_stereo_items = stereo_items
        self._fused_lidar_items = lidar_items
        self._det3d_classes_present = seen_classes
        self._det3d_stamp = time.monotonic()

    def _det2d_cb(self, msg: Detection2DArray) -> None:
        """
        Yalnızca LiDAR dikey görüş açısının üzerinde kalabilen yüksek trafik ışıkları ve
        ince direkli tabelalar için 2B görünür boyuttan geometrik yedek mesafe üretir.
        """
        focal = float(self.get_parameter("focal_length_px").value)
        img_w = float(self.get_parameter("image_width_px").value)
        fallbacks: list[StereoBbox] = []

        for det in msg.detections:
            cls_name = str(det.id).strip()
            score = 0.75
            if det.results:
                if not cls_name:
                    cls_name = str(det.results[0].hypothesis.class_id).strip()
                score = float(det.results[0].hypothesis.score)
            if not (is_traffic_sign(cls_name) or parse_light_color(cls_name) is not None):
                continue

            cx = float(det.bbox.center.position.x)
            cy = float(det.bbox.center.position.y)
            bw = max(2.0, float(det.bbox.size_x))
            bh = max(2.0, float(det.bbox.size_y))
            real_h = 0.85 if parse_light_color(cls_name) is not None else 0.60
            est_dist = max(1.0, min(30.0, (focal * real_h) / bh))
            est_lat = -((cx - (img_w * 0.5)) * est_dist) / focal

            fallbacks.append(
                StereoBbox(
                    class_name=cls_name,
                    confidence=score,
                    bbox_px=(cx - bw * 0.5, cy - bh * 0.5, cx + bw * 0.5, cy + bh * 0.5),
                    distance_m=est_dist,
                    lateral_m=est_lat,
                )
            )

        self._fallback_2d_items = fallbacks
        self._det2d_stamp = time.monotonic()

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        heading_deg = (90.0 - math.degrees(math.atan2(siny, cosy))) % 360.0
        yaw_rate_dps = math.degrees(msg.angular_velocity.z)
        self._imu = ImuSample(heading_deg=heading_deg, yaw_rate_dps=yaw_rate_dps)

    def _tick(self) -> None:
        now = time.monotonic()
        timeout_s = float(self.get_parameter("hardware_motion_enable_timeout_s").value)
        fail_safe = bool(self.get_parameter("hardware_motion_enable_fail_safe_stop").value)

        motion_ok = (now - self._motion_enable_stamp) <= timeout_s
        if not motion_ok and fail_safe:
            self._pub_estop.publish(Bool(data=True))
            self._pub_speed.publish(Float32(data=0.0))
            self._pub_steer.publish(Float32(data=0.0))
            self._pub_has_steer.publish(Bool(data=False))
            return

        if bool(self.get_parameter("require_autonomy_enable").value) and not bool(self._autonomy_enable):
            self._pub_estop.publish(Bool(data=False))
            self._pub_speed.publish(Float32(data=1.0))
            self._pub_steer.publish(Float32(data=0.0))
            self._pub_has_steer.publish(Bool(data=False))
            return

        if not self._motion_enable:
            self._pub_estop.publish(Bool(data=True))
            self._pub_speed.publish(Float32(data=0.0))
            self._pub_steer.publish(Float32(data=0.0))
            self._pub_has_steer.publish(Bool(data=False))
            return

        if self._reset_requested:
            self._sign.reset()
            self._light.reset()
            self._slalom.reset()
            self._obstacle = ObstacleLogic()
            self._parking = ParkingLogic()
            self._reset_requested = False

        det3d_fresh = (now - self._det3d_stamp) < self.DET3D_TIMEOUT_S
        det2d_fresh = (now - self._det2d_stamp) < self.DET2D_TIMEOUT_S
        lane_fresh = (now - self._lane_bounds_stamp) < self.LANE_BOUNDS_TIMEOUT_S

        stereo_list: list[StereoBbox] = list(self._fused_stereo_items) if det3d_fresh else []
        if det2d_fresh:
            for fb in self._fallback_2d_items:
                if fb.class_name not in self._det3d_classes_present or not det3d_fresh:
                    stereo_list.append(fb)

        lidar_list: list[LidarObstacle] = list(self._fused_lidar_items) if det3d_fresh else []
        lane = self._lane_bounds if lane_fresh else None

        frame = fuse(stereo=stereo_list, lidar=lidar_list, imu=self._imu)

        sign_state = self._sign.update(frame.sign_dets)
        light_state = self._light.update(frame.light_dets, vehicle_speed_mps=self._vehicle_speed_mps)

        lidar_obs = frame.lidar_obstacle_dets
        stereo_obs = frame.stereo_obstacle_dets

        filtered_lidar_obs = list(lidar_obs)
        if lane is not None and lane.is_valid:
            filtered_lidar_obs = [
                d
                for d in lidar_obs
                if (
                    d.kind not in {"barrier", "cone", "vehicle", "unknown"}
                    or lane_contains_lateral(lane, float(d.lateral_m))
                )
            ]

        obs_input = [d for d in filtered_lidar_obs if d.kind != "pedestrian"] + [
            d for d in stereo_obs if d.kind == "pedestrian"
        ]
        slalom_input = [d for d in filtered_lidar_obs if d.kind in {"cone", "barrier", "unknown"}]

        obs_state = self._obstacle.update(obs_input)
        slalom_state = self._slalom.update(slalom_input)
        park_dets = parking_detections_from_signs(frame.sign_dets)
        park_state = self._parking.update(park_dets)

        self._pub_turn_permissions.publish(
            String(
                data=json.dumps(
                    {
                        "left": bool(sign_state.turn_permissions.left),
                        "straight": bool(sign_state.turn_permissions.straight),
                        "right": bool(sign_state.turn_permissions.right),
                        "forced_direction": sign_state.turn_permissions.forced_direction,
                    },
                    ensure_ascii=False,
                )
            )
        )

        candidates: list[Candidate] = []

        if light_state.must_stop:
            candidates.append(
                Candidate(name="light", emergency_stop=True, speed_cap=0.0, reasons=[ReasonCode.LIGHT_MUST_STOP])
            )
        elif float(light_state.speed_cap_ratio) < 1.0:
            lr = (
                ReasonCode.LIGHT_RED_SLOW
                if light_state.active_color == LightColor.RED
                else ReasonCode.LIGHT_YELLOW_SLOW
            )
            candidates.append(
                Candidate(name="light", emergency_stop=False, speed_cap=float(light_state.speed_cap_ratio), reasons=[lr])
            )

        if sign_state.must_stop_soon:
            candidates.append(
                Candidate(name="sign", emergency_stop=True, speed_cap=0.0, reasons=[ReasonCode.SIGN_MUST_STOP])
            )
        elif float(sign_state.speed_cap_ratio) < 1.0:
            candidates.append(
                Candidate(
                    name="sign",
                    emergency_stop=False,
                    speed_cap=float(sign_state.speed_cap_ratio),
                    reasons=[ReasonCode.SIGN_SPEED_CAP],
                )
            )

        if obs_state.emergency_stop:
            candidates.append(
                Candidate(name="obstacle", emergency_stop=True, speed_cap=0.0, reasons=[ReasonCode.OBSTACLE_EMERGENCY_STOP])
            )
        if obs_state.road_blocked:
            candidates.append(
                Candidate(name="obstacle", emergency_stop=True, speed_cap=0.0, reasons=[ReasonCode.ROAD_BLOCKED])
            )
        if float(obs_state.speed_cap_ratio) < 1.0:
            reasons = [ReasonCode.STATIC_AVOID] if obs_state.suggest_lane_change else []
            candidates.append(
                Candidate(name="obstacle", emergency_stop=False, speed_cap=float(obs_state.speed_cap_ratio), reasons=reasons)
            )

        if self._park_mode and not park_state.complete:
            reasons = [ReasonCode.PARK_MODE]
            if bool(park_state.no_eligible_spot):
                reasons.append(ReasonCode.PARK_NO_ELIGIBLE)
            candidates.append(
                Candidate(
                    name="park",
                    emergency_stop=False,
                    speed_cap=float(park_state.speed_ratio),
                    steer_override=float(park_state.steering),
                    reasons=reasons,
                )
            )

        if slalom_state.aktif:
            candidates.append(
                Candidate(
                    name="slalom",
                    emergency_stop=False,
                    speed_cap=0.55,
                    steer_override=float(slalom_state.steering),
                    reasons=[ReasonCode.SLALOM],
                )
            )

        if obs_state.suggest_lane_change and not obs_state.road_blocked:
            steer_bias = -0.6 if obs_state.avoidance_direction == "left" else 0.6
            candidates.append(
                Candidate(
                    name="static_avoid",
                    emergency_stop=False,
                    speed_cap=0.35,
                    steer_override=float(steer_bias),
                    reasons=[ReasonCode.STATIC_AVOID],
                )
            )

        if (
            (lane is not None and lane.is_valid)
            and bool(obs_state.dynamic_avoid_active)
            and (obs_state.dynamic_avoidance_direction in {"left", "right"})
        ):
            steer_bias = -0.25 if obs_state.dynamic_avoidance_direction == "left" else 0.25
            candidates.append(
                Candidate(
                    name="dynamic_avoid",
                    emergency_stop=False,
                    speed_cap=0.2,
                    steer_override=float(steer_bias),
                    reasons=[ReasonCode.DYNAMIC_AVOID],
                )
            )

        if not det3d_fresh and not det2d_fresh and bool(self.get_parameter("fail_safe_stop_on_all_sensors_lost").value):
            candidates.append(
                Candidate(name="failsafe", emergency_stop=True, speed_cap=0.0, reasons=[ReasonCode.ALL_SENSORS_LOST])
            )
        elif not det3d_fresh:
            candidates.append(
                Candidate(
                    name="failsafe",
                    emergency_stop=False,
                    speed_cap=float(self.get_parameter("perception_missing_speed_cap").value),
                )
            )

        decision = self._arbiter.arbitrate(
            candidates=candidates,
            lane=lane,
            lane_required_for_avoidance=bool(self.get_parameter("require_lane_bounds_for_avoidance").value),
        )

        # --- Şerit İhlali Metriği (Gerçek araç hızıyla birlikte) ---
        if bool(self.get_parameter("publish_lane_violation").value):
            half_w = float(self.get_parameter("vehicle_half_width_m").value)
            bucket_s = float(self.get_parameter("lane_violation_bucket_s").value)
            self._lane_violation.bucket_s = max(1.0, bucket_s)
            outside = (
                wheels_outside_lane(lane=lane, half_width_m=half_w)
                if (lane_fresh and lane is not None and lane.is_valid)
                else False
            )
            self._lane_violation.update(now_s=now, outside=bool(outside), speed_mps=self._vehicle_speed_mps)
            self._pub_lane_violation.publish(Bool(data=bool(outside)))
            self._pub_lane_violation_count.publish(Int32(data=int(self._lane_violation.violation_count)))
            self._pub_lane_violation_seconds.publish(Float32(data=float(self._lane_violation.outside_accum_s)))

        green_elapsed = float(light_state.green_elapsed_s) if light_state.green_elapsed_s is not None else -1.0
        self._pub_green_elapsed.publish(Float32(data=green_elapsed))

        # --- Otomatik Far ve Sinyalizasyon Komutları (STM32 Bridge'e gider) ---
        tunnel_sign_active = SignClass.TUNNEL in getattr(sign_state, "active_signs", [])
        headlight_on = bool(self._plan_in_tunnel or tunnel_sign_active)
        hazard_on = bool(
            park_state.complete
            or obs_state.emergency_stop
            or obs_state.road_blocked
        )
        sig_left = False
        sig_right = False
        if not hazard_on:
            forced_dir = sign_state.turn_permissions.forced_direction
            if decision.has_steer_override and decision.steer_override < -0.15:
                sig_left = True
            elif decision.has_steer_override and decision.steer_override > 0.15:
                sig_right = True
            elif forced_dir in {"left", "pass_left"}:
                sig_left = True
            elif forced_dir in {"right", "pass_right"}:
                sig_right = True

        self._pub_headlight.publish(Bool(data=headlight_on))
        self._pub_sig_hazard.publish(Bool(data=hazard_on))
        if not hazard_on:
            self._pub_sig_left.publish(Bool(data=sig_left))
            self._pub_sig_right.publish(Bool(data=sig_right))

        if bool(self.get_parameter("publish_decision_debug").value):
            try:
                self._pub_decision_debug.publish(
                    String(
                        data=json.dumps(
                            {
                                "ts_monotonic": now,
                                "fresh": {
                                    "licam_3d": det3d_fresh,
                                    "yolo_2d": det2d_fresh,
                                    "lane_bounds": lane_fresh,
                                },
                                "lane_bounds": (
                                    None
                                    if lane is None
                                    else {
                                        "left_y_m": lane.left_y_m,
                                        "right_y_m": lane.right_y_m,
                                        "margin_m": lane.margin_m,
                                    }
                                ),
                                "entry_blocked": bool(sign_state.entry_blocked),
                                "final": {
                                    "emergency_stop": decision.emergency_stop,
                                    "speed_cap": decision.speed_cap,
                                    "has_steer_override": decision.has_steer_override,
                                    "steer_override": decision.steer_override,
                                    "reasons": [r.value for r in decision.reasons],
                                },
                            },
                            ensure_ascii=False,
                        )
                    )
                )
            except Exception:
                pass

        self._pub_park_complete.publish(Bool(data=bool(park_state.complete)))
        self._pub_estop.publish(Bool(data=bool(decision.emergency_stop)))
        self._pub_speed.publish(Float32(data=float(decision.speed_cap)))
        self._pub_steer.publish(Float32(data=float(decision.steer_override)))
        self._pub_has_steer.publish(Bool(data=bool(decision.has_steer_override)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BehaviorPlannerNode()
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
