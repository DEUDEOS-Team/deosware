from __future__ import annotations

"""
hailo_perception_pipeline_node — Tek Süreç İçi Çift-HEF Hailo-8 Yürütücüsü.

`YoloDetector2DNode` (detection.hef) ve `RoadSegmentationNode` (lane_seg.hef) düğümlerini
aynı Python sürecinde `MultiThreadedExecutor` ile koşturur. Bu sayede:
  - Her iki HEF modeli de tek bir `VDevice(HailoSchedulingAlgorithm.ROUND_ROBIN)` örneğini
    paylaşır (`hailort_service` gerektirmez, `/dev/hailo0` çakışması yaşanmaz).
  - İki düğüm ROS 2 grafiğinde bağımsız isim ve parametreleriyle (`yolo_detector_2d_node`,
    `road_segmentation_node`) görünmeye devam eder.
"""

import rclpy
from rclpy.executors import MultiThreadedExecutor

from deos_object_detector_2d.yolo_detector_2d_node import YoloDetector2DNode
from deos_road_segmentation.road_segmentation_node import RoadSegmentationNode


def main(args=None) -> None:
    rclpy.init(args=args)
    yolo_node = YoloDetector2DNode()
    road_node = RoadSegmentationNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(yolo_node)
    executor.add_node(road_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        road_node.destroy_node()
        yolo_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
