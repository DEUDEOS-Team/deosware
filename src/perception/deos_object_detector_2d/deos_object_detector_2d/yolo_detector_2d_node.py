from __future__ import annotations

"""
yolo_detector_2d_node — Hailo-8 / Ultralytics YOLOv8 2B Nesne, Levha ve Trafik Işığı Tespiti.

Mimari Rol:
  - `/deos/sensors/camera/color/image_raw` görüntüsünü alır.
  - Kalıcı UINT8 `InferVStreams` + paylaşımlı `VDevice` (`HailoModelSession`) ile çıkarım yapar.
  - Hailo entegre NMS, 3-stride DFL (64-kanal) ve birleşik `cx,cy,w,h` çıktı formatlarının
    üçünü de otomatik tanıyıp çözer (`test_detection_hef.py` kanıtlanmış çözücüsü).
  - Tüm tespit etiketlerini `licam_fusion` ve `deos_algorithms` paketlerinin beklediği
    canonical sınıf adlarına dönüştürerek `/deos/perception/stereo/detections_2d`
    (`vision_msgs/Detection2DArray`) topic'inde yayınlar.
  - Gereksiz 3x3 piksel derinlik örneklemesi kaldırılmıştır; gerçek 3B konumlandırma
    tamamen C++ `licam_fusion` bileşeni tarafından gerçekleştirilir.
"""

import os
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from deos_algorithms.ros_topic_layout import build_deos_topics
from deos_logging.hailo_runtime import HailoModelSession
from deos_logging.logger import DeosLogger

PRE_NMS_TOPK = 300

DEFAULT_COMPETITION_CLASSES: list[str] = [
    "pedestrian",
    "vehicle",
    "cone",
    "barrier",
    "traffic_light_red",
    "traffic_light_yellow",
    "traffic_light_green",
    "dur tabelası",
    "girilmez",
    "yaya gecidi",
    "durak",
    "park",
    "park yapilmaz",
    "tunel",
    "isikli isaret cihazi",
    "saga donulmez",
    "sola donulmez",
    "sağdan gidiniz",
    "soldan gidin",
    "saga mecburi",
    "sola mecburi",
    "ileri mecburi",
    "ileri ve saga mecburi yon",
    "ileri ve sola mecburi yon",
    "ileriden saga mecburi yon",
    "ileriden sola mecburi yon",
    "doner kavsak",
    "sol seridin sonu",
    "sag seridin sonu",
    "iki yonlu yol",
]

COCO_TO_DEOS: dict[int, str] = {
    0: "pedestrian",
    1: "bicycle",
    2: "vehicle",
    3: "vehicle",
    5: "vehicle",
    7: "vehicle",
    9: "traffic_light_red",
    11: "dur tabelası",
}

# Türkçe / İngilizce / Roboflow alt-çizgili tüm varyasyonları canonical isimlere eşler
CANONICAL_ALIASES: dict[str, str] = {
    # Engeller
    "person": "pedestrian",
    "pedestrian": "pedestrian",
    "insan": "pedestrian",
    "yaya": "pedestrian",
    "car": "vehicle",
    "vehicle": "vehicle",
    "arac": "vehicle",
    "araç": "vehicle",
    "araba": "vehicle",
    "otomobil": "vehicle",
    "truck": "vehicle",
    "bus": "vehicle",
    "cone": "cone",
    "traffic_cone": "cone",
    "koni": "cone",
    "duba": "cone",
    "barrier": "barrier",
    "bariyer": "barrier",
    "engel": "barrier",
    # Trafik Işıkları
    "red": "traffic_light_red",
    "red_light": "traffic_light_red",
    "traffic_light_red": "traffic_light_red",
    "kirmizi": "traffic_light_red",
    "kırmızı": "traffic_light_red",
    "kirmizi_isik": "traffic_light_red",
    "kirmizi isik": "traffic_light_red",
    "yellow": "traffic_light_yellow",
    "yellow_light": "traffic_light_yellow",
    "traffic_light_yellow": "traffic_light_yellow",
    "sari": "traffic_light_yellow",
    "sarı": "traffic_light_yellow",
    "sari_isik": "traffic_light_yellow",
    "sari isik": "traffic_light_yellow",
    "green": "traffic_light_green",
    "green_light": "traffic_light_green",
    "traffic_light_green": "traffic_light_green",
    "yesil": "traffic_light_green",
    "yeşil": "traffic_light_green",
    "yesil_isik": "traffic_light_green",
    "yesil isik": "traffic_light_green",
    # Yarışma Tabelaları (TrafficSignLogic.SignClass ile bire bir eşleşir)
    "stop": "dur tabelası",
    "stop_sign": "dur tabelası",
    "stop sign": "dur tabelası",
    "dur": "dur tabelası",
    "dur_tabelasi": "dur tabelası",
    "dur tabelasi": "dur tabelası",
    "dur tabelası": "dur tabelası",
    "no_entry": "girilmez",
    "girilmez": "girilmez",
    "ters_yon": "girilmez",
    "crosswalk": "yaya gecidi",
    "pedestrian_crossing": "yaya gecidi",
    "yaya_gecidi": "yaya gecidi",
    "yaya gecidi": "yaya gecidi",
    "yaya geçidi": "yaya gecidi",
    "bus_stop": "durak",
    "station": "durak",
    "durak": "durak",
    "parking": "park",
    "park": "park",
    "park_yeri": "park",
    "park yeri": "park",
    "no_parking": "park yapilmaz",
    "park_yapilmaz": "park yapilmaz",
    "park yapilmaz": "park yapilmaz",
    "park yapılamaz": "park yapilmaz",
    "park_yasak": "park yapilmaz",
    "tunnel": "tunel",
    "tunel": "tunel",
    "tünel": "tunel",
    "traffic_light_ahead": "isikli isaret cihazi",
    "isikli_isaret": "isikli isaret cihazi",
    "isikli isaret": "isikli isaret cihazi",
    "isikli_isaret_cihazi": "isikli isaret cihazi",
    "no_right_turn": "saga donulmez",
    "saga_donulmez": "saga donulmez",
    "sağa dönülmez": "saga donulmez",
    "no_left_turn": "sola donulmez",
    "sola_donulmez": "sola donulmez",
    "sola dönülmez": "sola donulmez",
    "keep_right": "sağdan gidiniz",
    "sagdan_gidiniz": "sağdan gidiniz",
    "sagdan gidiniz": "sağdan gidiniz",
    "keep_left": "soldan gidin",
    "soldan_gidin": "soldan gidin",
    "soldan gidiniz": "soldan gidin",
    "must_right": "saga mecburi",
    "turn_right": "saga mecburi",
    "saga_mecburi": "saga mecburi",
    "saga_mecburi_yon": "saga mecburi",
    "sağa mecburi": "saga mecburi",
    "must_left": "sola mecburi",
    "turn_left": "sola mecburi",
    "sola_mecburi": "sola mecburi",
    "sola_mecburi_yon": "sola mecburi",
    "must_straight": "ileri mecburi",
    "go_straight": "ileri mecburi",
    "ileri_mecburi": "ileri mecburi",
    "ileri_mecburi_yon": "ileri mecburi",
    "straight_or_right": "ileri ve saga mecburi yon",
    "ileri_ve_saga_mecburi_yon": "ileri ve saga mecburi yon",
    "straight_or_left": "ileri ve sola mecburi yon",
    "ileri_ve_sola_mecburi_yon": "ileri ve sola mecburi yon",
    "ahead_then_right": "ileriden saga mecburi yon",
    "ileriden_saga_mecburi_yon": "ileriden saga mecburi yon",
    "ahead_then_left": "ileriden sola mecburi yon",
    "ileriden_sola_mecburi_yon": "ileriden sola mecburi yon",
    "roundabout": "doner kavsak",
    "doner_kavsak": "doner kavsak",
    "döner kavşak": "doner kavsak",
    "kavsak": "doner kavsak",
    "left_lane_ends": "sol seridin sonu",
    "sol_seridin_sonu": "sol seridin sonu",
    "right_lane_ends": "sag seridin sonu",
    "sag_seridin_sonu": "sag seridin sonu",
    "two_way": "iki yonlu yol",
    "iki_yonlu_yol": "iki yonlu yol",
}


def canonicalize_label(raw: str) -> str:
    norm = raw.strip().lower().replace("-", "_")
    if norm in CANONICAL_ALIASES:
        return CANONICAL_ALIASES[norm]
    spaced = norm.replace("_", " ")
    return CANONICAL_ALIASES.get(spaced, spaced)


def _sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -88, 88)))


def _nms(boxes_xyxy: np.ndarray, scores: np.ndarray, iou_thr: float) -> np.ndarray:
    if len(boxes_xyxy) == 0:
        return np.array([], dtype=int)
    xywh = np.empty_like(boxes_xyxy)
    xywh[:, 0] = boxes_xyxy[:, 0]
    xywh[:, 1] = boxes_xyxy[:, 1]
    xywh[:, 2] = boxes_xyxy[:, 2] - boxes_xyxy[:, 0]
    xywh[:, 3] = boxes_xyxy[:, 3] - boxes_xyxy[:, 1]
    idx = cv2.dnn.NMSBoxes(xywh.tolist(), scores.tolist(), 0.0, iou_thr)
    return idx.flatten() if len(idx) > 0 else np.array([], dtype=int)


def decode_hailo_outputs(
    raw_outputs: dict,
    output_names: list[str],
    output_shapes: dict,
    conf_thr: float,
    iou_thr: float,
    num_classes: int,
    model_h: int,
    model_w: int,
    orig_h: int,
    orig_w: int,
) -> list[dict]:
    is_nms = False
    for name in output_names:
        try:
            np.asarray(raw_outputs[name], dtype=np.float32)
        except (ValueError, TypeError):
            is_nms = True
            break

    if is_nms:
        dets: list[dict] = []
        for name in output_names:
            out = raw_outputs[name]
            try:
                batch0 = out[0]
            except (IndexError, TypeError):
                continue
            for cls_id, cls_dets in enumerate(batch0):
                if cls_dets is None:
                    continue
                try:
                    cls_arr = np.asarray(cls_dets, dtype=np.float32)
                except (ValueError, TypeError):
                    continue
                if cls_arr.ndim < 2 or cls_arr.shape[0] == 0 or cls_arr.shape[1] < 5:
                    continue
                for row in cls_arr:
                    score = float(row[4])
                    if score < conf_thr:
                        continue
                    # Not: Hailo YOLOv8 NMS çıktısı genelde [y_min, x_min, y_max, x_max, score] veya
                    # [x1, y1, x2, y2, score] üretir; normalize (<=1.05) ve model pikseli desteklenir.
                    c0, c1, c2, c3 = float(row[0]), float(row[1]), float(row[2]), float(row[3])
                    if max(c0, c1, c2, c3) <= 1.05:
                        # Hailo RT built-in NMS normalized format is [ymin, xmin, ymax, xmax]
                        oy1 = max(0.0, c0 * orig_h)
                        ox1 = max(0.0, c1 * orig_w)
                        oy2 = min(float(orig_h), c2 * orig_h)
                        ox2 = min(float(orig_w), c3 * orig_w)
                    else:
                        ox1 = max(0.0, c0 * orig_w / model_w)
                        oy1 = max(0.0, c1 * orig_h / model_h)
                        ox2 = min(float(orig_w), c2 * orig_w / model_w)
                        oy2 = min(float(orig_h), c3 * orig_h / model_h)
                    if ox2 > ox1 + 1.0 and oy2 > oy1 + 1.0:
                        dets.append({"cls_id": int(cls_id), "score": score, "bbox": (ox1, oy1, ox2, oy2)})
        return dets

    # 3-stride DFL decode (64-kanallı bbox tensörü varsa)
    has_dfl = any(len(s) >= 1 and s[-1] == 64 for s in output_shapes.values())
    if has_dfl:
        dfl_weights = np.arange(16, dtype=np.float32)
        stride_groups: dict[tuple, dict] = {}
        inferred_classes = num_classes
        for name in output_names:
            try:
                arr = np.asarray(raw_outputs[name], dtype=np.float32)
            except (ValueError, TypeError):
                continue
            if arr.ndim != 4:
                continue
            _, rh, rw, rc = arr.shape
            grp = stride_groups.setdefault((rh, rw), {})
            if rc == 64:
                grp["bbox"] = arr
            elif rc != 32:  # 32 segmentasyon maske katsayısı kanalıdır
                grp["cls"] = arr
                inferred_classes = int(rc)

        all_boxes, all_scores, all_cls = [], [], []
        for (gh, gw), grp in stride_groups.items():
            if "bbox" not in grp or "cls" not in grp:
                continue
            stride = model_h // gh
            cls_raw = grp["cls"][0].reshape(-1, inferred_classes)
            cls_scores = _sigmoid(cls_raw)
            max_scores = np.max(cls_scores, axis=1)
            valid = max_scores >= conf_thr
            if not valid.any():
                continue

            valid_scores = max_scores[valid]
            valid_cls_ids = np.argmax(cls_scores[valid], axis=1)

            bbox_dfl = grp["bbox"][0].reshape(-1, 64)[valid].reshape(-1, 4, 16)
            exp_b = np.exp(bbox_dfl - bbox_dfl.max(axis=2, keepdims=True))
            sfmx = exp_b / exp_b.sum(axis=2, keepdims=True)
            dist = (sfmx * dfl_weights).sum(axis=2)

            xg, yg = np.meshgrid(np.arange(gw), np.arange(gh))
            xg = xg.reshape(-1)[valid]
            yg = yg.reshape(-1)[valid]

            x1 = (xg + 0.5 - dist[:, 0]) * stride * (orig_w / model_w)
            y1 = (yg + 0.5 - dist[:, 1]) * stride * (orig_h / model_h)
            x2 = (xg + 0.5 + dist[:, 2]) * stride * (orig_w / model_w)
            y2 = (yg + 0.5 + dist[:, 3]) * stride * (orig_h / model_h)

            all_boxes.append(np.column_stack([x1, y1, x2, y2]))
            all_scores.append(valid_scores)
            all_cls.append(valid_cls_ids)

        if all_boxes:
            boxes = np.clip(np.concatenate(all_boxes), 0, max(orig_w, orig_h))
            scores = np.concatenate(all_scores)
            cls_ids = np.concatenate(all_cls)
            if len(scores) > PRE_NMS_TOPK:
                top = np.argsort(scores)[::-1][:PRE_NMS_TOPK]
                boxes, scores, cls_ids = boxes[top], scores[top], cls_ids[top]
            keep = _nms(boxes, scores, iou_thr)
            return [
                {
                    "cls_id": int(cls_ids[i]),
                    "score": float(scores[i]),
                    "bbox": (float(boxes[i][0]), float(boxes[i][1]), float(boxes[i][2]), float(boxes[i][3])),
                }
                for i in keep
            ]

    # Birleşik [N, 4 + C] fallback
    all_boxes, all_scores, all_cls = [], [], []
    sx, sy = orig_w / model_w, orig_h / model_h
    for name in output_names:
        try:
            arr = np.asarray(raw_outputs[name], dtype=np.float32)
        except (ValueError, TypeError):
            continue
        if arr.ndim == 4:
            arr = arr[0].reshape(-1, arr.shape[-1])
        elif arr.ndim == 3:
            arr = arr[0]
        elif arr.ndim != 2:
            continue
        if arr.shape[1] < 5:
            continue
        cx, cy, bw, bh = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]
        cls_raw = arr[:, 4:]
        scores = np.max(cls_raw, axis=1)
        cls_ids = np.argmax(cls_raw, axis=1)
        valid = scores >= conf_thr
        if not valid.any():
            continue
        x1 = (cx[valid] - bw[valid] * 0.5) * sx
        y1 = (cy[valid] - bh[valid] * 0.5) * sy
        x2 = (cx[valid] + bw[valid] * 0.5) * sx
        y2 = (cy[valid] + bh[valid] * 0.5) * sy
        all_boxes.append(np.column_stack([x1, y1, x2, y2]))
        all_scores.append(scores[valid])
        all_cls.append(cls_ids[valid])

    if not all_boxes:
        return []
    boxes = np.clip(np.concatenate(all_boxes), 0, max(orig_w, orig_h))
    scores = np.concatenate(all_scores)
    cls_ids = np.concatenate(all_cls)
    keep = _nms(boxes, scores, iou_thr)
    return [
        {
            "cls_id": int(cls_ids[i]),
            "score": float(scores[i]),
            "bbox": (float(boxes[i][0]), float(boxes[i][1]), float(boxes[i][2]), float(boxes[i][3])),
        }
        for i in keep
    ]


class YoloDetector2DNode(Node):
    def __init__(self) -> None:
        super().__init__("yolo_detector_2d_node")
        self.logger = DeosLogger(self.get_logger(), "yolo_detector_2d_node")

        self.declare_parameter("deos_root", "/deos")
        topics = build_deos_topics(str(self.get_parameter("deos_root").value))
        self.declare_parameter("rgb_topic", topics["sensors_camera_color"])
        self.declare_parameter("detections_2d_topic", topics["perception_detections_2d"])
        self.declare_parameter("model_path", "/ros2_ws/models/detection.hef")
        self.declare_parameter("classes_file", "")
        self.declare_parameter("model_backend", "hailo")
        self.declare_parameter("conf_threshold", 0.35)
        self.declare_parameter("iou_threshold", 0.45)
        self.declare_parameter("use_coco_mapping", False)
        self.declare_parameter("hailo_use_scheduler", True)
        self.declare_parameter("class_names", DEFAULT_COMPETITION_CLASSES)

        self._conf_thr = float(self.get_parameter("conf_threshold").value)
        self._iou_thr = float(self.get_parameter("iou_threshold").value)
        self._use_coco = bool(self.get_parameter("use_coco_mapping").value)
        self._use_scheduler = bool(self.get_parameter("hailo_use_scheduler").value)
        self._class_names = self._load_class_names()

        self._bridge = CvBridge()
        self._hailo_session: Optional[HailoModelSession] = None
        self._ultra_model = None
        self._backend = "none"

        model_path = str(self.get_parameter("model_path").value)
        backend = str(self.get_parameter("model_backend").value).strip().lower()
        if model_path and os.path.exists(model_path):
            self._init_model(model_path, backend)
        else:
            self.logger.warning(
                f"Model dosyası bulunamadı ({model_path}) — boş Detection2DArray kalp atışı yayınlanacak."
            )

        # SensorData (Best Effort) veya Reliable her iki aboneyle de eşleşmesi için Reliable(10)
        # Not: licam_fusion SensorDataQoS (Best Effort) ile abone olduğu için Reliable yayıncı tam uyumludur!
        self._pub_2d = self.create_publisher(
            Detection2DArray, str(self.get_parameter("detections_2d_topic").value), 10
        )
        self.create_subscription(
            Image, str(self.get_parameter("rgb_topic").value), self._rgb_cb, 10
        )

        self.logger.info(
            f"yolo_detector_2d_node ready | backend={self._backend} | classes={len(self._class_names)}"
        )

    def _load_class_names(self) -> list[str]:
        explicit_file = str(self.get_parameter("classes_file").value).strip()
        model_path = Path(str(self.get_parameter("model_path").value))
        candidates = []
        if explicit_file:
            candidates.append(Path(explicit_file))
        if model_path.name:
            candidates.extend([
                model_path.with_suffix(".txt"),
                model_path.with_suffix(".names"),
                model_path.parent / "classes.txt",
            ])
        for cand in candidates:
            if cand.is_file():
                lines = [
                    canonicalize_label(ln)
                    for ln in cand.read_text(encoding="utf-8").splitlines()
                    if ln.strip() and not ln.strip().startswith("#")
                ]
                if lines:
                    self.logger.info(f"Sınıf listesi dosyadan yüklendi ({len(lines)} sınıf): {cand}")
                    return lines

        raw_list = list(self.get_parameter("class_names").value or DEFAULT_COMPETITION_CLASSES)
        return [canonicalize_label(str(x)) for x in raw_list]

    def _init_model(self, path: str, backend: str) -> None:
        if backend == "hailo" or path.endswith(".hef"):
            try:
                self._hailo_session = HailoModelSession(path, use_scheduler=self._use_scheduler)
                self._backend = "hailo"
                self.logger.info(
                    f"Hailo-8 YOLOv8 HEF hazır: {path} ({self._hailo_session.input_w}x{self._hailo_session.input_h})"
                )
                return
            except Exception as exc:
                self.logger.error(f"Hailo model yüklenemedi: {exc}")
                if path.endswith(".hef"):
                    return

        try:
            from ultralytics import YOLO  # type: ignore

            self._ultra_model = YOLO(path)
            self._backend = "ultralytics"
            self.logger.info(f"Ultralytics YOLO yüklendi: {path}")
        except Exception as exc:
            self.logger.error(f"Ultralytics yükleme hatası: {exc}")

    def _resolve_class_name(self, cls_id: int, raw_name: Optional[str] = None) -> str:
        if self._use_coco:
            return canonicalize_label(COCO_TO_DEOS.get(cls_id, raw_name or f"cls_{cls_id}"))
        if raw_name and not raw_name.isdigit():
            return canonicalize_label(raw_name)
        if 0 <= cls_id < len(self._class_names):
            return self._class_names[cls_id]
        return f"unknown_{cls_id}"

    def _rgb_cb(self, msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.logger.error(f"cv_bridge hatası: {exc}")
            return

        orig_h, orig_w = frame.shape[:2]
        dets = self._infer(frame, orig_w, orig_h)

        det_array = Detection2DArray()
        det_array.header = msg.header
        if not det_array.header.frame_id:
            det_array.header.frame_id = "camera_color_frame"

        for d in dets:
            x1, y1, x2, y2 = d["bbox"]
            cls_name = d["class_name"]
            score = float(d["confidence"])

            det2d = Detection2D()
            det2d.header = det_array.header
            det2d.id = cls_name
            det2d.bbox.center.position.x = float((x1 + x2) * 0.5)
            det2d.bbox.center.position.y = float((y1 + y2) * 0.5)
            det2d.bbox.size_x = float(max(1.0, x2 - x1))
            det2d.bbox.size_y = float(max(1.0, y2 - y1))

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = cls_name
            hyp.hypothesis.score = score
            det2d.results.append(hyp)
            det_array.detections.append(det2d)

        self._pub_2d.publish(det_array)

    def _infer(self, frame_bgr: np.ndarray, orig_w: int, orig_h: int) -> list[dict]:
        if self._hailo_session is not None:
            try:
                sess = self._hailo_session
                resized = cv2.resize(frame_bgr, (sess.input_w, sess.input_h))
                rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
                batch = np.expand_dims(np.ascontiguousarray(rgb), axis=0)
                raw_outputs = sess.infer(batch)
                decoded = decode_hailo_outputs(
                    raw_outputs=raw_outputs,
                    output_names=sess.output_names,
                    output_shapes=sess.output_shapes,
                    conf_thr=self._conf_thr,
                    iou_thr=self._iou_thr,
                    num_classes=max(1, len(self._class_names)),
                    model_h=sess.input_h,
                    model_w=sess.input_w,
                    orig_h=orig_h,
                    orig_w=orig_w,
                )
                return [
                    {
                        "class_name": self._resolve_class_name(int(d["cls_id"])),
                        "confidence": float(d["score"]),
                        "bbox": d["bbox"],
                    }
                    for d in decoded
                ]
            except Exception as exc:
                self.logger.error(f"Hailo çıkarım hatası: {exc}")
                return []

        if self._ultra_model is not None:
            try:
                results = self._ultra_model(frame_bgr, conf=self._conf_thr, iou=self._iou_thr, verbose=False)
                out: list[dict] = []
                for r in results:
                    if r.boxes is None:
                        continue
                    for box in r.boxes:
                        cls_id = int(box.cls[0])
                        raw_name = self._ultra_model.names.get(cls_id)
                        cls_name = self._resolve_class_name(cls_id, str(raw_name) if raw_name else None)
                        conf = float(box.conf[0])
                        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
                        out.append({"class_name": cls_name, "confidence": conf, "bbox": (x1, y1, x2, y2)})
                return out
            except Exception as exc:
                self.logger.error(f"Ultralytics çıkarım hatası: {exc}")
                return []

        return []

    def destroy_node(self) -> None:
        if self._hailo_session is not None:
            self._hailo_session.close()
            self._hailo_session = None
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloDetector2DNode()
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
