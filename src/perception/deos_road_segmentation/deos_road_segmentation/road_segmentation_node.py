from __future__ import annotations

"""
road_segmentation_node — Hailo-8 YOLOv8n-seg Yol/Şerit Segmentasyonu ve Metrik Sınır Çıkarımı.

Ürettiği Çıktılar:
  1) `/deos/perception/lane/center_pts` (`Float32MultiArray`): `[x0, y0, x1, y1, ...]` piksel orta noktaları
  2) `/deos/perception/lane/bounds` (`Float32MultiArray`): `[left_y_m, right_y_m]` (`base_link` çerçevesinde
     +Y sol, -Y sağ metrik yol kenarı sınırları — engel kaçınma ve şerit ihlali takibini besler!)
  3) `/deos/perception/lane/debug` (`String`, opsiyonel JSON)
"""

import json
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray, String

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.hailo_runtime import HailoModelSession
from deos_logging.logger import DeosLogger

INPUT_SIZE = 640
IOU_THRESH = 0.45
NUM_CLASSES = 2       # 0 = Road, 1 = Alternative
PRE_NMS_TOPK = 300
ROAD_CLASS_ID = 0

ROI_BOT = 0.88
ROI_TOP_L = 0.05
ROI_TOP_R = 0.95
ROI_BOT_L = 0.05
ROI_BOT_R = 0.95
BOTTOM_BAND_RATIO = 0.15


def compute_sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -88, 88)))


def apply_nms(boxes_xyxy: np.ndarray, scores: np.ndarray, iou_threshold: float) -> np.ndarray:
    if len(boxes_xyxy) == 0:
        return np.array([], dtype=int)
    boxes_xywh = np.empty_like(boxes_xyxy)
    boxes_xywh[:, 0] = boxes_xyxy[:, 0]
    boxes_xywh[:, 1] = boxes_xyxy[:, 1]
    boxes_xywh[:, 2] = boxes_xyxy[:, 2] - boxes_xyxy[:, 0]
    boxes_xywh[:, 3] = boxes_xyxy[:, 3] - boxes_xyxy[:, 1]
    indices = cv2.dnn.NMSBoxes(boxes_xywh.tolist(), scores.tolist(), 0.0, iou_threshold)
    return indices.flatten() if len(indices) > 0 else np.array([], dtype=int)


def decode_yolov8_seg_tensors(
    raw_outputs: dict,
    confidence_threshold: float,
    iou_threshold: float,
    num_classes: int = 2,
) -> tuple:
    # Dinamik katman eşleme: farklı derlenmiş yolov8*_seg HEF katman isimleriyle de çalışır
    proto_key = None
    stride_map: dict[tuple[int, int], dict[str, np.ndarray]] = {}
    for k, val in raw_outputs.items():
        arr = np.asarray(val, dtype=np.float32)
        if arr.ndim != 4:
            continue
        _, h, w, c = arr.shape
        if h == 160 and w == 160 and c == 32:
            proto_key = k
        else:
            grp = stride_map.setdefault((h, w), {})
            if c == 64:
                grp["bbox"] = arr
            elif c == 32:
                grp["mask"] = arr
            elif c == num_classes:
                grp["cls"] = arr

    if proto_key is None:
        return [], [], [], [], None

    proto_tensor = np.asarray(raw_outputs[proto_key], dtype=np.float32)[0].transpose(2, 0, 1)
    dfl_weights = np.arange(16, dtype=np.float32)
    all_boxes, all_scores, all_coefs, all_classes = [], [], [], []

    for (height, width), grp in sorted(stride_map.items(), reverse=True):
        if not ("bbox" in grp and "cls" in grp and "mask" in grp):
            continue
        stride = INPUT_SIZE // height
        cls_pred = grp["cls"][0].reshape(-1, num_classes)
        cls_scores = compute_sigmoid(cls_pred)
        max_scores = np.max(cls_scores, axis=1)
        valid_indices = max_scores >= confidence_threshold
        if not valid_indices.any():
            continue

        valid_scores = max_scores[valid_indices]
        valid_classes = np.argmax(cls_scores[valid_indices], axis=1)

        bbox_dfl = grp["bbox"][0].reshape(-1, 64)[valid_indices].reshape(-1, 4, 16)
        exp_dfl = np.exp(bbox_dfl - np.max(bbox_dfl, axis=2, keepdims=True))
        softmax_dfl = exp_dfl / np.sum(exp_dfl, axis=2, keepdims=True)
        distances = np.sum(softmax_dfl * dfl_weights, axis=2)

        x_grid, y_grid = np.meshgrid(np.arange(width), np.arange(height))
        x_grid = x_grid.reshape(-1)[valid_indices]
        y_grid = y_grid.reshape(-1)[valid_indices]

        x_min = (x_grid + 0.5 - distances[:, 0]) * stride
        y_min = (y_grid + 0.5 - distances[:, 1]) * stride
        x_max = (x_grid + 0.5 + distances[:, 2]) * stride
        y_max = (y_grid + 0.5 + distances[:, 3]) * stride
        valid_coefs = grp["mask"][0].reshape(-1, 32)[valid_indices]

        all_boxes.append(np.column_stack([x_min, y_min, x_max, y_max]))
        all_scores.append(valid_scores)
        all_coefs.append(valid_coefs)
        all_classes.append(valid_classes)

    if not all_boxes:
        return [], [], [], [], None

    boxes_xyxy = np.clip(np.concatenate(all_boxes, axis=0), 0, INPUT_SIZE)
    scores = np.concatenate(all_scores, axis=0)
    coefs = np.concatenate(all_coefs, axis=0)
    classes = np.concatenate(all_classes, axis=0)

    valid_area = (boxes_xyxy[:, 2] - boxes_xyxy[:, 0]) > 1.0
    boxes_xyxy = boxes_xyxy[valid_area]
    scores = scores[valid_area]
    coefs = coefs[valid_area]
    classes = classes[valid_area]
    if len(boxes_xyxy) == 0:
        return [], [], [], [], None

    if len(scores) > PRE_NMS_TOPK:
        top = np.argsort(scores)[::-1][:PRE_NMS_TOPK]
        boxes_xyxy, scores, coefs, classes = boxes_xyxy[top], scores[top], coefs[top], classes[top]

    keep = apply_nms(boxes_xyxy, scores, iou_threshold)
    if len(keep) == 0:
        return [], [], [], [], None

    return boxes_xyxy[keep], classes[keep], scores[keep], coefs[keep], proto_tensor


def process_mask_prototypes(boxes_xyxy, mask_coefs, proto_tensor, orig_h: int, orig_w: int) -> list[np.ndarray]:
    _, proto_h, proto_w = proto_tensor.shape
    proto_flat = proto_tensor.reshape(32, -1)
    binary_masks = []
    for i in range(len(boxes_xyxy)):
        mask_map = compute_sigmoid(mask_coefs[i] @ proto_flat).reshape(proto_h, proto_w)
        x1, y1, x2, y2 = boxes_xyxy[i]
        px1 = int(max(0, x1 / INPUT_SIZE * proto_w))
        py1 = int(max(0, y1 / INPUT_SIZE * proto_h))
        px2 = int(min(proto_w, x2 / INPUT_SIZE * proto_w))
        py2 = int(min(proto_h, y2 / INPUT_SIZE * proto_h))
        crop = np.zeros_like(mask_map)
        if py2 > py1 and px2 > px1:
            crop[py1:py2, px1:px2] = mask_map[py1:py2, px1:px2]
        full_mask = cv2.resize(crop, (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
        binary_masks.append(full_mask > 0.5)
    return binary_masks


def keep_bottom_component(m: np.ndarray, band_ratio: float = BOTTOM_BAND_RATIO) -> np.ndarray:
    ys = np.where(m > 0)[0]
    if len(ys) == 0:
        return m
    num, labels = cv2.connectedComponents(m, connectivity=8)
    if num <= 2:
        return m
    h = m.shape[0]
    y_bottom = int(ys.max())
    band_top = max(0, int(y_bottom - h * band_ratio))
    band_labels = labels[band_top:y_bottom + 1, :]
    band_labels = band_labels[band_labels > 0]
    if len(band_labels) == 0:
        return m
    keep = int(np.bincount(band_labels).argmax())
    return (labels == keep).astype(np.uint8)


class RoadSegmentationNode(Node):
    def __init__(self) -> None:
        super().__init__("road_segmentation_node")
        self.logger = DeosLogger(self.get_logger(), "road_segmentation_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("image_topic", topics["sensors_camera_color"])
        self.declare_parameter("camera_info_topic", topics["sensors_camera_color_info"])
        self.declare_parameter("out_center_pts_topic", topics["perception_lane_center_pts"])
        self.declare_parameter("out_lane_bounds_topic", topics["perception_lane_bounds"])
        self.declare_parameter("publish_debug", False)
        self.declare_parameter("debug_topic", topics["perception_lane_debug"])

        self.declare_parameter("hef_path", "/ros2_ws/models/lane_seg.hef")
        self.declare_parameter("conf_thresh", 0.501)  # Sigmoid tabanı 0.500 olduğu için 0.501 kritik!
        self.declare_parameter("roi_top_ratio", 0.60)
        self.declare_parameter("smooth_alpha", 0.35)
        self.declare_parameter("max_detections", 3)
        self.declare_parameter("camera_height_m", 1.37)
        self.declare_parameter("hailo_use_scheduler", True)

        self._conf_thresh = float(self.get_parameter("conf_thresh").value)
        self._roi_top = float(self.get_parameter("roi_top_ratio").value)
        self._smooth_alpha = float(self.get_parameter("smooth_alpha").value)
        self._max_dets = int(self.get_parameter("max_detections").value)
        self._cam_height_m = float(self.get_parameter("camera_height_m").value)
        self._use_scheduler = bool(self.get_parameter("hailo_use_scheduler").value)

        # Kamera içsel parametreleri (CameraInfo gelene kadar 640x480 D415 varsayılanları)
        self._fx = 600.0
        self._fy = 600.0
        self._cx = 320.0
        self._cy = 240.0

        self._bridge = CvBridge()
        self._smooth_state: dict[int, float] = {}
        self._bounds_ema: Optional[tuple[float, float]] = None
        self._morph_kernel = np.ones((7, 7), np.uint8)
        self._hailo_session: Optional[HailoModelSession] = None

        hef_path = Path(str(self.get_parameter("hef_path").value))
        if hef_path.is_file():
            try:
                self._hailo_session = HailoModelSession(
                    str(hef_path), use_scheduler=self._use_scheduler
                )
                self.logger.info(f"road_segmentation_node: Hailo HEF hazır ({hef_path})")
            except Exception as exc:
                self.logger.error(f"Hailo segmentasyon HEF yüklenemedi: {exc}")
        else:
            self.logger.warning(f"Segmentasyon HEF bulunamadı: {hef_path}")

        self._pub_pts = self.create_publisher(
            Float32MultiArray, str(self.get_parameter("out_center_pts_topic").value), 10
        )
        self._pub_bounds = self.create_publisher(
            Float32MultiArray, str(self.get_parameter("out_lane_bounds_topic").value), 10
        )
        self._pub_dbg = self.create_publisher(
            String, str(self.get_parameter("debug_topic").value), 10
        )

        self.create_subscription(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), self._cam_info_cb, 10
        )
        self.create_subscription(
            Image, str(self.get_parameter("image_topic").value), self._image_cb, 10
        )

    def _cam_info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self._fx = float(msg.k[0])
            self._fy = float(msg.k[4])
            self._cx = float(msg.k[2])
            self._cy = float(msg.k[5])

    def _extract_road_geometry(
        self, h: int, w: int, masks: list[np.ndarray], class_ids: np.ndarray
    ) -> tuple[list[tuple[int, int]], Optional[tuple[float, float]]]:
        roi_pts = np.array([[
            (int(w * ROI_BOT_L), int(h * ROI_BOT)),
            (int(w * ROI_BOT_R), int(h * ROI_BOT)),
            (int(w * ROI_TOP_R), int(h * self._roi_top)),
            (int(w * ROI_TOP_L), int(h * self._roi_top)),
        ]], dtype=np.int32)
        roi_mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillPoly(roi_mask, roi_pts, 255)

        best_m: Optional[np.ndarray] = None
        best_area = 0
        for mask, cls_id in zip(masks, class_ids):
            if int(cls_id) != ROAD_CLASS_ID:
                continue
            m = mask.astype(np.uint8)
            if m.shape[0] != h or m.shape[1] != w:
                m = cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self._morph_kernel)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self._morph_kernel)
            m = cv2.bitwise_and(m, roi_mask)
            area = int(np.count_nonzero(m))
            if area > best_area:
                best_area = area
                best_m = m

        if best_m is None or best_area < 100:
            return [], None

        best_m = keep_bottom_component(best_m)
        new_cx: dict[int, float] = {}
        pts: list[tuple[int, int]] = []
        left_ys_m: list[float] = []
        right_ys_m: list[float] = []

        for y in range(int(h * ROI_BOT) - 1, int(h * self._roi_top), -15):
            xs = np.where(best_m[y, :] > 0)[0]
            if len(xs) < 6:
                continue
            cx = float(np.median(xs))
            if y in self._smooth_state:
                cx = self._smooth_alpha * cx + (1.0 - self._smooth_alpha) * self._smooth_state[y]
            new_cx[y] = cx
            pts.append((int(round(cx)), y))

            # Düz zemin iğne-deliği izdüşümüyle sol/sağ yol kenarının base_link (+Y sol, -Y sağ) karşılığı
            dy_px = float(y) - self._cy
            if dy_px > 25.0:
                depth_m = (self._cam_height_m * self._fy) / dy_px
                if 1.5 <= depth_m <= 8.0:
                    x_left_px = float(xs[0])
                    x_right_px = float(xs[-1])
                    y_left_m = -((x_left_px - self._cx) * depth_m) / self._fx
                    y_right_m = -((x_right_px - self._cx) * depth_m) / self._fx
                    if y_left_m > y_right_m + 0.8:
                        left_ys_m.append(y_left_m)
                        right_ys_m.append(y_right_m)

        self._smooth_state = new_cx

        bounds: Optional[tuple[float, float]] = None
        if left_ys_m and right_ys_m:
            raw_l = float(np.median(left_ys_m))
            raw_r = float(np.median(right_ys_m))
            if self._bounds_ema is None:
                self._bounds_ema = (raw_l, raw_r)
            else:
                a = 0.35
                self._bounds_ema = (
                    a * raw_l + (1.0 - a) * self._bounds_ema[0],
                    a * raw_r + (1.0 - a) * self._bounds_ema[1],
                )
            bounds = self._bounds_ema

        return pts, bounds

    def _image_cb(self, msg: Image) -> None:
        if self._hailo_session is None:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.logger.error(f"cv_bridge: {exc}")
            return

        orig_h, orig_w = frame.shape[:2]
        resized = cv2.resize(frame, (self._hailo_session.input_w, self._hailo_session.input_h))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        tensor_input = np.expand_dims(np.ascontiguousarray(rgb), axis=0)

        try:
            raw_outputs = self._hailo_session.infer(tensor_input)
        except Exception as exc:
            self.logger.error(f"Hailo seg inference: {exc}")
            return

        boxes, class_ids, scores, coefs, proto = decode_yolov8_seg_tensors(
            raw_outputs, self._conf_thresh, IOU_THRESH, NUM_CLASSES
        )

        masks: list[np.ndarray] = []
        valid_cls = np.array([], dtype=int)
        if len(boxes) > 0 and proto is not None:
            boxes_np = np.asarray(boxes, dtype=np.float32)
            cls_np = np.asarray(class_ids, dtype=int)
            scores_np = np.asarray(scores, dtype=np.float32)
            coefs_np = np.asarray(coefs, dtype=np.float32)

            sel = cls_np == ROAD_CLASS_ID
            boxes_np, cls_np, scores_np, coefs_np = (
                boxes_np[sel], cls_np[sel], scores_np[sel], coefs_np[sel]
            )
            if len(boxes_np) > 0:
                order = np.argsort(scores_np)[::-1][: self._max_dets]
                boxes_np, valid_cls, scores_np, coefs_np = (
                    boxes_np[order], cls_np[order], scores_np[order], coefs_np[order]
                )
                masks = process_mask_prototypes(boxes_np, coefs_np, proto, orig_h, orig_w)

        pts, bounds = self._extract_road_geometry(orig_h, orig_w, masks, valid_cls)

        msg_pts = Float32MultiArray()
        msg_pts.data = [float(v) for (x, y) in pts for v in (x, y)]
        self._pub_pts.publish(msg_pts)

        if bounds is not None:
            msg_bounds = Float32MultiArray()
            msg_bounds.data = [float(bounds[0]), float(bounds[1])]
            self._pub_bounds.publish(msg_bounds)

        if bool(self.get_parameter("publish_debug").value):
            self._pub_dbg.publish(
                String(
                    data=json.dumps(
                        {
                            "n_pts": len(pts),
                            "n_masks": len(masks),
                            "bounds_lr_m": list(bounds) if bounds else None,
                            "img": {"w": orig_w, "h": orig_h},
                        },
                        ensure_ascii=False,
                    )
                )
            )

    def destroy_node(self) -> None:
        if self._hailo_session is not None:
            self._hailo_session.close()
            self._hailo_session = None
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RoadSegmentationNode()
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
