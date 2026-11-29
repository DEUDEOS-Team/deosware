from __future__ import annotations

import json
import math
import time
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool, Float32, String

from deos_algorithms.geo_utils import EARTH_RADIUS_M
from deos_algorithms.geojson_mission_reader import GeoJsonMissionReader
from deos_algorithms.mission_manager import MissionManager
from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_algorithms.route_graph import (
    build_graph_from_centerlines_geojson,
    load_centerlines_geojson,
    nearest_node_id,
)
from deos_algorithms.route_planner import (
    advance_mission_index_by_position,
    route_mission_plan_via_graph,
    route_mission_plan_without_graph,
    route_remaining_mission_via_graph,
)
from deos_algorithms.waypoint_manager import GpsPosition
from deos_logging.logger import DeosLogger

GPS_TIMEOUT_SLOW_S = 2.0
GPS_TIMEOUT_STOP_S = 5.0
SPEED_DECAY_PER_SEC = 0.2
TURN_RULE_APPLY_DISTANCE_M = 8.0


def _param_as_bool(v) -> bool:
    if isinstance(v, bool):
        return v
    if isinstance(v, str):
        return v.strip().lower() in ("true", "1", "yes", "on")
    return bool(v)


def _angle_diff_deg(a: float, b: float) -> float:
    return (float(a) - float(b) + 180.0) % 360.0 - 180.0


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(float(lat1))
    phi2 = math.radians(float(lat2))
    dl = math.radians(float(lon2) - float(lon1))
    y = math.sin(dl) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _enu_yaw_to_compass_deg(enu_yaw_deg: float, offset_deg: float = 0.0) -> float:
    """
    ROS ENU Yaw (Doğu = 0°, CCW pozitif: Kuzey = +90°) açısını
    Coğrafi Pusula Azimutuna (Kuzey = 0°, CW pozitif: Doğu = +90°) dönüştürür.
    """
    return (90.0 - float(enu_yaw_deg) + float(offset_deg)) % 360.0


class MissionPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_planner_node")
        self.logger = DeosLogger(self.get_logger(), "mission_planner_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))

        self.declare_parameter("mission_file", "")
        self.declare_parameter("centerlines_file", "")
        self.declare_parameter("centerlines_round_decimals", 7)
        self.declare_parameter("tunnel_mandatory", True)
        self.declare_parameter("mission_only_reorder_by_nearest", True)
        self.declare_parameter("mission_only_keep_park_last", True)
        self.declare_parameter("require_go_signal", True)
        self.declare_parameter("go_topic", topics["hardware_motion_enable"])
        self.declare_parameter("heading_offset_deg", 0.0)
        self.declare_parameter("heading_source", "final_odom")
        self.declare_parameter("final_odom_topic", topics["localization_odom_final"])
        self.declare_parameter("gps_fix_topic", topics["sensors_gps_fix"])
        self.declare_parameter("imu_topic", topics["sensors_imu"])
        self.declare_parameter("perception_turn_permissions_topic", topics["perception_fusion_turn_permissions"])
        self.declare_parameter("perception_decision_debug_topic", topics["perception_fusion_decision_debug"])
        self.declare_parameter("perception_park_complete_topic", topics["perception_fusion_park_complete"])
        self.declare_parameter("planning_steering_topic", topics["planning_steering_ref"])
        self.declare_parameter("planning_speed_topic", topics["planning_speed_limit"])
        self.declare_parameter("planning_current_task_topic", topics["planning_current_task"])
        self.declare_parameter("planning_arrived_topic", topics["planning_arrived"])
        self.declare_parameter("planning_park_mode_topic", topics["planning_park_mode"])
        self.declare_parameter("planning_park_remaining_topic", topics["planning_park_remaining_s"])
        self.declare_parameter("planning_in_tunnel_topic", topics["planning_in_tunnel"])

        mission_file = str(self.get_parameter("mission_file").value)
        centerlines_file = str(self.get_parameter("centerlines_file").value)
        centerlines_round = int(self.get_parameter("centerlines_round_decimals").value)
        self._tunnel_mandatory = _param_as_bool(self.get_parameter("tunnel_mandatory").value)
        self._mission_only_reorder = _param_as_bool(self.get_parameter("mission_only_reorder_by_nearest").value)
        self._mission_only_keep_park_last = _param_as_bool(self.get_parameter("mission_only_keep_park_last").value)
        self._heading_offset = float(self.get_parameter("heading_offset_deg").value)
        self._require_go = _param_as_bool(self.get_parameter("require_go_signal").value)
        self._go_ok = False

        self._manager: MissionManager | None = None
        self._base_plan = None
        if mission_file:
            try:
                self._base_plan = GeoJsonMissionReader().read_file(mission_file)
            except Exception as exc:
                self.logger.error(f"Mission GeoJSON okunamadı ({mission_file}): {exc}")
        else:
            self.logger.warning("mission_file parametresi boş — global waypoint takibi pasif")

        self._route_graph = None
        if centerlines_file:
            try:
                gj = load_centerlines_geojson(centerlines_file)
                self._route_graph = build_graph_from_centerlines_geojson(
                    gj, coord_round_decimals=centerlines_round
                )
                n_nodes = len(self._route_graph.nodes)
                n_edges = sum(len(v) for v in self._route_graph.adj.values())
                self.logger.info(f"Centerlines yüklendi: nodes={n_nodes} edges={n_edges}")
            except Exception as exc:
                self.logger.error(f"Centerlines yüklenemedi ({centerlines_file}): {exc}")

        self._blocked_edges: set[tuple[int, int]] = set()
        self._road_blocked = False
        self._entry_blocked = False
        self._mission_idx = 0
        self._last_turn_replan_sig = ""
        self._last_turn_replan_t = 0.0

        if self._base_plan is not None:
            plan = self._base_plan
            if self._route_graph is not None:
                try:
                    plan = route_mission_plan_via_graph(
                        self._base_plan,
                        self._route_graph,
                        tunnel_mandatory=self._tunnel_mandatory,
                    )
                except Exception as exc:
                    self.logger.error(f"Graf rota hesabı başarısız, ham görev kullanılacak: {exc}")
            else:
                plan = route_mission_plan_without_graph(
                    self._base_plan,
                    reorder_checkpoints_by_nearest=self._mission_only_reorder,
                    keep_park_last=self._mission_only_keep_park_last,
                )
            self._manager = MissionManager(plan)
            self.logger.info(f"Görev yüklendi: {len(plan)} rota noktası")

        self._heading_deg = 0.0
        self._gps_stamp = 0.0
        self._final_odom_stamp = 0.0

        # Tünel içi GPS kesintisinde odom/final tabanlı dead-reckoning çapası
        self._anchor_lat: Optional[float] = None
        self._anchor_lon: Optional[float] = None
        self._anchor_odom_x: float = 0.0
        self._anchor_odom_y: float = 0.0
        self._latest_odom_x: float = 0.0
        self._latest_odom_y: float = 0.0

        self._last_steering = 0.0
        self._last_speed = 0.0
        self._last_task = ""
        self._in_tunnel = False
        self._turn_perm: dict | None = None

        self._pub_steer = self.create_publisher(Float32, str(self.get_parameter("planning_steering_topic").value), 10)
        self._pub_speed = self.create_publisher(Float32, str(self.get_parameter("planning_speed_topic").value), 10)
        self._pub_task = self.create_publisher(String, str(self.get_parameter("planning_current_task_topic").value), 10)
        self._pub_arrived = self.create_publisher(Bool, str(self.get_parameter("planning_arrived_topic").value), 10)
        self._pub_park_mode = self.create_publisher(Bool, str(self.get_parameter("planning_park_mode_topic").value), 10)
        self._pub_park_remaining = self.create_publisher(
            Float32, str(self.get_parameter("planning_park_remaining_topic").value), 10
        )
        self._pub_in_tunnel = self.create_publisher(Bool, str(self.get_parameter("planning_in_tunnel_topic").value), 10)

        self.create_subscription(NavSatFix, str(self.get_parameter("gps_fix_topic").value), self._gps_cb, 10)
        self.create_subscription(Imu, str(self.get_parameter("imu_topic").value), self._imu_cb, 10)
        self.create_subscription(Odometry, str(self.get_parameter("final_odom_topic").value), self._final_odom_cb, 10)
        self.create_subscription(
            String, str(self.get_parameter("perception_turn_permissions_topic").value), self._turn_perm_cb, 10
        )
        self.create_subscription(
            String, str(self.get_parameter("perception_decision_debug_topic").value), self._decision_debug_cb, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("perception_park_complete_topic").value), self._park_complete_cb, 10
        )
        self.create_subscription(Bool, str(self.get_parameter("go_topic").value), self._go_cb, 10)

        self.create_timer(0.1, self._tick_dead_reckoning)  # 10 Hz kesintisiz planlama döngüsü

    def _check_if_in_tunnel(self, lat: float, lon: float) -> bool:
        if self._route_graph is None:
            return False
        try:
            cur_id = int(nearest_node_id(self._route_graph, lat=lat, lon=lon))
            for edge in self._route_graph.adj.get(cur_id, []):
                if bool(edge.props.get("tunnel", False)):
                    return True
        except Exception:
            pass
        return False

    def _turn_blocked_edges(self, *, cur_node: int, heading_deg: float) -> set[tuple[int, int]]:
        if self._turn_perm is None or self._route_graph is None:
            return set()

        forced = self._turn_perm.get("forced_direction")
        left_ok = bool(self._turn_perm.get("left", True))
        straight_ok = bool(self._turn_perm.get("straight", True))
        right_ok = bool(self._turn_perm.get("right", True))

        if forced in {"pass_left", "pass_right", "roundabout", None}:
            forced = None

        by_id = {n.id: n for n in self._route_graph.nodes}
        n0 = by_id.get(int(cur_node))
        if n0 is None:
            return set()

        blocked: set[tuple[int, int]] = set()
        for e in self._route_graph.adj.get(int(cur_node), []):
            n1 = by_id.get(int(e.v))
            if n1 is None:
                continue
            b = _bearing_deg(n0.lat, n0.lon, n1.lat, n1.lon)
            rel = _angle_diff_deg(b, float(heading_deg))  # + => right, - => left

            is_left = rel <= -25.0
            is_right = rel >= 25.0
            is_straight = abs(rel) < 25.0

            if forced == "left":
                if not is_left:
                    blocked.add((int(e.u), int(e.v)))
                continue
            if forced == "right":
                if not is_right:
                    blocked.add((int(e.u), int(e.v)))
                continue
            if forced == "straight":
                if not is_straight:
                    blocked.add((int(e.u), int(e.v)))
                continue

            if (not left_ok) and is_left:
                blocked.add((int(e.u), int(e.v)))
            if (not right_ok) and is_right:
                blocked.add((int(e.u), int(e.v)))
            if (not straight_ok) and is_straight:
                blocked.add((int(e.u), int(e.v)))

        return blocked

    def _go_cb(self, msg: Bool) -> None:
        self._go_ok = bool(msg.data)

    def _park_complete_cb(self, msg: Bool) -> None:
        if self._manager is not None and bool(msg.data):
            self._manager.notify_park_completed()

    def _turn_perm_cb(self, msg: String) -> None:
        try:
            self._turn_perm = json.loads(msg.data) if msg.data else None
        except Exception:
            self._turn_perm = None

    def _decision_debug_cb(self, msg: String) -> None:
        try:
            d = json.loads(msg.data) if msg.data else {}
            reasons = d.get("final", {}).get("reasons") or d.get("reasons") or []
            self._road_blocked = any(str(r) == "road_blocked" for r in reasons)
            self._entry_blocked = bool(d.get("entry_blocked", False))
        except Exception:
            self._road_blocked = False
            self._entry_blocked = False

    def _apply_turn_permissions(self, steer: float, dist_to_wp_m: float) -> tuple[float, float]:
        if self._turn_perm is None or dist_to_wp_m > TURN_RULE_APPLY_DISTANCE_M:
            return steer, 1.0

        forced = self._turn_perm.get("forced_direction")
        left_ok = bool(self._turn_perm.get("left", True))
        straight_ok = bool(self._turn_perm.get("straight", True))
        right_ok = bool(self._turn_perm.get("right", True))

        if forced == "left":
            return min(steer, -0.6), 0.7
        if forced == "right":
            return max(steer, 0.6), 0.7
        if forced == "straight":
            return 0.0, 0.7
        if forced == "pass_left":
            return min(steer, -0.35), 0.8
        if forced == "pass_right":
            return max(steer, 0.35), 0.8
        if forced == "roundabout":
            return steer, 0.6

        if not left_ok and steer < -0.2:
            return 0.0, 0.6
        if not right_ok and steer > 0.2:
            return 0.0, 0.6
        if not straight_ok and abs(steer) < 0.2:
            return (0.35 if right_ok else (-0.35 if left_ok else 0.0)), 0.6

        return steer, 1.0

    def _imu_cb(self, msg: Imu) -> None:
        if str(self.get_parameter("heading_source").value).strip().lower() != "imu":
            return
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        enu_deg = math.degrees(math.atan2(siny, cosy))
        self._heading_deg = _enu_yaw_to_compass_deg(enu_deg, self._heading_offset)

    def _final_odom_cb(self, msg: Odometry) -> None:
        self._final_odom_stamp = time.monotonic()
        self._latest_odom_x = float(msg.pose.pose.position.x)
        self._latest_odom_y = float(msg.pose.pose.position.y)
        if str(self.get_parameter("heading_source").value).strip().lower() != "final_odom":
            return
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        enu_deg = math.degrees(math.atan2(siny, cosy))
        self._heading_deg = _enu_yaw_to_compass_deg(enu_deg, self._heading_offset)

    def _gps_cb(self, msg: NavSatFix) -> None:
        self._gps_stamp = time.monotonic()
        lat = float(msg.latitude)
        lon = float(msg.longitude)
        self._anchor_lat = lat
        self._anchor_lon = lon
        self._anchor_odom_x = self._latest_odom_x
        self._anchor_odom_y = self._latest_odom_y
        self._step_planner(lat=lat, lon=lon, using_dead_reckoning=False)

    def _tick_dead_reckoning(self) -> None:
        now = time.monotonic()
        if self._manager is None:
            self._publish(0.0, 0.0, "no_mission", False, False, 0.0, False)
            return

        gps_age = (now - self._gps_stamp) if self._gps_stamp > 0.0 else float("inf")
        if gps_age <= 0.35:
            return  # Taze GPS zaten _gps_cb üzerinden besliyor

        # Tünel veya geçici GNSS gölgesinde odom/final (EKF + Tekerlek Hızı + IMU) ile konum sürdür!
        odom_fresh = self._final_odom_stamp > 0.0 and (now - self._final_odom_stamp) <= 0.4
        if odom_fresh and self._anchor_lat is not None and self._anchor_lon is not None:
            dx_east = self._latest_odom_x - self._anchor_odom_x
            dy_north = self._latest_odom_y - self._anchor_odom_y
            dlat = math.degrees(dy_north / EARTH_RADIUS_M)
            cos_lat = max(0.1, math.cos(math.radians(self._anchor_lat)))
            dlon = math.degrees(dx_east / (EARTH_RADIUS_M * cos_lat))
            est_lat = self._anchor_lat + dlat
            est_lon = self._anchor_lon + dlon
            self._step_planner(lat=est_lat, lon=est_lon, using_dead_reckoning=True)
        else:
            decayed_speed = self._apply_gps_timeout(self._last_speed, using_dead_reckoning=False)
            self._publish(self._last_steering, decayed_speed, self._last_task, False, False, 0.0, self._in_tunnel)

    def _step_planner(self, *, lat: float, lon: float, using_dead_reckoning: bool) -> None:
        if self._manager is None:
            self._publish(0.0, 0.0, "no_mission", False, False, 0.0, False)
            return

        self._in_tunnel = self._check_if_in_tunnel(lat, lon) or using_dead_reckoning
        pos = GpsPosition(lat=lat, lon=lon, heading_deg=self._heading_deg)

        if self._require_go and not self._go_ok:
            wp_state, mission_dec = self._manager.update(pos, now_s=time.monotonic())
            self._last_steering = float(wp_state.steering_ref)
            self._last_speed = 0.0
            self._last_task = "waiting_go"
            self._publish(
                self._last_steering, 0.0, self._last_task, False,
                mission_dec.park_mode, mission_dec.park_remaining_s, self._in_tunnel
            )
            return

        if self._base_plan is not None:
            self._mission_idx = advance_mission_index_by_position(
                self._base_plan, start_index=self._mission_idx, lat=pos.lat, lon=pos.lon
            )

        wp_state, mission_dec = self._manager.update(pos, now_s=time.monotonic())

        do_replan = (
            self._route_graph is not None
            and self._base_plan is not None
            and not bool(mission_dec.park_mode)
            and (
                self._road_blocked
                or self._entry_blocked
                or (self._turn_perm is not None and float(wp_state.distance_to_wp_m) <= TURN_RULE_APPLY_DISTANCE_M)
            )
        )
        if do_replan:
            try:
                cur_node = int(nearest_node_id(self._route_graph, lat=pos.lat, lon=pos.lon))
                if wp_state.current_wp is not None and (self._road_blocked or self._entry_blocked):
                    nxt_node = int(
                        nearest_node_id(
                            self._route_graph,
                            lat=float(wp_state.current_wp.lat),
                            lon=float(wp_state.current_wp.lon),
                        )
                    )
                    if cur_node != nxt_node:
                        self._blocked_edges.add((cur_node, nxt_node))

                turn_blocks = self._turn_blocked_edges(cur_node=cur_node, heading_deg=float(self._heading_deg))
                sig = json.dumps(
                    {
                        "road_blocked": bool(self._road_blocked),
                        "turn_perm": self._turn_perm,
                        "turn_blocks_n": len(turn_blocks),
                        "mission_idx": int(self._mission_idx),
                        "cur_node": int(cur_node),
                    },
                    sort_keys=True,
                    ensure_ascii=False,
                )
                now_m = time.monotonic()
                if (not self._road_blocked) and sig == self._last_turn_replan_sig and (now_m - self._last_turn_replan_t) < 0.8:
                    raise RuntimeError("replan debounce")

                new_plan = route_remaining_mission_via_graph(
                    self._base_plan,
                    self._route_graph,
                    current_lat=pos.lat,
                    current_lon=pos.lon,
                    start_index=self._mission_idx,
                    blocked_edges=set(self._blocked_edges) | set(turn_blocks),
                    tunnel_mandatory=self._tunnel_mandatory,
                )
                if new_plan.points:
                    self._manager = MissionManager(new_plan)
                    self._road_blocked = False
                    self._entry_blocked = False
                    self._last_turn_replan_sig = sig
                    self._last_turn_replan_t = now_m
                    wp_state, mission_dec = self._manager.update(pos, now_s=time.monotonic())
                    self.logger.warning(
                        f"REPLAN OK -> {len(new_plan.points)} nokta (blocked={len(self._blocked_edges)})"
                    )
            except Exception as exc:
                if str(exc) != "replan debounce":
                    self.logger.error(f"REPLAN hatası: {exc}")

        steer = float(wp_state.steering_ref)
        base_speed = float(wp_state.speed_limit_ratio) * float(mission_dec.speed_cap_ratio)
        steer, turn_speed_mul = self._apply_turn_permissions(steer, float(wp_state.distance_to_wp_m))
        base_speed *= float(turn_speed_mul)
        speed = self._apply_gps_timeout(base_speed, using_dead_reckoning=using_dead_reckoning)

        self._last_steering = steer
        self._last_speed = speed
        self._last_task = str(wp_state.current_task or "")

        self._publish(
            steer, speed, self._last_task, bool(wp_state.arrived),
            mission_dec.park_mode, mission_dec.park_remaining_s, self._in_tunnel
        )

    def _apply_gps_timeout(self, base_speed: float, *, using_dead_reckoning: bool) -> float:
        age = (time.monotonic() - self._gps_stamp) if self._gps_stamp > 0.0 else float("inf")
        if age < GPS_TIMEOUT_SLOW_S:
            return base_speed
        # Tünel içi dead-reckoning aktifken 30 saniyeye kadar %65 hızla tüneli geçmeye izin ver
        if using_dead_reckoning and age < 30.0:
            return min(base_speed, 0.65)
        if age < GPS_TIMEOUT_STOP_S:
            return base_speed * 0.5
        excess = age - GPS_TIMEOUT_STOP_S
        return max(0.0, base_speed - excess * SPEED_DECAY_PER_SEC)

    def _publish(
        self,
        steer: float,
        speed: float,
        task: str,
        arrived: bool,
        park_mode: bool,
        park_remaining_s: float,
        in_tunnel: bool,
    ) -> None:
        self._pub_steer.publish(Float32(data=float(steer)))
        self._pub_speed.publish(Float32(data=float(speed)))
        self._pub_task.publish(String(data=str(task)))
        self._pub_arrived.publish(Bool(data=bool(arrived)))
        self._pub_park_mode.publish(Bool(data=bool(park_mode)))
        self._pub_park_remaining.publish(Float32(data=float(park_remaining_s)))
        self._pub_in_tunnel.publish(Bool(data=bool(in_tunnel)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionPlannerNode()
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
