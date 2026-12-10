#!/usr/bin/env python3
"""
LanderPi YOLOv8 PPE Detector Node — Phase 3.E
==============================================

Trigger-tabanlı KKD (Kişisel Koruyucu Donanım) tespit node'u.

Mimari:
    - Sürekli /depth_cam/image_raw'a abone olur, son frame'i bellekte tutar
    - /yolo/inspection_trigger geldiğinde son frame üzerinde YOLOv8n inference yapar
    - Sonuçları /anomaly_report (JSON String) ve /yolo/annotated_image (Image) olarak yayınlar

Model: keremberke/yolov8n-hard-hat-detection (HuggingFace)
    Classes: {0: 'Hardhat', 1: 'NO-Hardhat'}
    mAP@0.5: 0.836

Topic'ler:
    Subscribe:
        /depth_cam/image_raw          (sensor_msgs/Image)  — Gazebo kamera RGB
        /yolo/inspection_trigger      (std_msgs/String)    — patrol_node tetiği

    Publish:
        /anomaly_report               (std_msgs/String)    — JSON inference sonucu
        /yolo/annotated_image         (sensor_msgs/Image)  — bbox'lı debug görüntü

Tez: Otonom Endüstriyel Denetim Robotu — Phase 3 (KKD denetim katmanı)
"""

import json
import os
import time
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

from ultralytics import YOLO


# Class adı renkleri (BGR) — Hardhat yeşil (compliant), NO-Hardhat kırmızı (violation)
CLASS_COLORS = {
    'Hardhat':    (0, 200, 0),     # yeşil
    'NO-Hardhat': (0, 0, 220),     # kırmızı
}


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector_node')

        # ---------- Model yükleme ----------
        pkg_share = get_package_share_directory('landerpi_description')
        model_path = os.path.join(pkg_share, 'models', 'hard_hat_yolov8n.pt')

        if not os.path.exists(model_path):
            # Fallback: source tarafı (geliştirme)
            alt_path = os.path.expanduser(
                '~/landerpi_ws/src/LanderPi/src/simulations/landerpi_description/models/hard_hat_yolov8n.pt'
            )
            if os.path.exists(alt_path):
                model_path = alt_path
                self.get_logger().warning(
                    f'[YOLO] Model not in install share, falling back to source: {alt_path}'
                )
            else:
                raise FileNotFoundError(
                    f'YOLO model not found at:\n  {model_path}\n  {alt_path}'
                )

        self.get_logger().info(f'[YOLO] Loading model: {model_path}')
        self.model = YOLO(model_path)
        self.get_logger().info(
            f'[YOLO] Model loaded. Classes: {self.model.names}'
        )

        # ---------- Parametreler ----------
        self.declare_parameter('confidence_threshold', 0.25)
        self.declare_parameter('image_topic', '/depth_cam/image_raw')
        self.declare_parameter('trigger_topic', '/yolo/inspection_trigger')
        self.conf_threshold = self.get_parameter('confidence_threshold').value
        image_topic   = self.get_parameter('image_topic').value
        trigger_topic = self.get_parameter('trigger_topic').value

        # ---------- State ----------
        self.bridge = CvBridge()
        self.latest_image = None       # En son alınan cv2 image
        self.latest_image_stamp = None  # ROS Time of latest image
        self.inference_count = 0

        # ---------- Subscribers ----------
        self.image_sub = self.create_subscription(
            Image, image_topic, self._image_callback, 1
        )
        self.trigger_sub = self.create_subscription(
            String, trigger_topic, self._trigger_callback, 10
        )

        # ---------- Publishers ----------
        self.report_pub = self.create_publisher(
            String, '/anomaly_report', 10
        )
        self.annotated_pub = self.create_publisher(
            Image, '/yolo/annotated_image', 1
        )

        self.get_logger().info(
            f'[YOLO] Subscribed: {image_topic}, {trigger_topic}'
        )
        self.get_logger().info(
            f'[YOLO] Publishing: /anomaly_report, /yolo/annotated_image'
        )
        self.get_logger().info(
            f'[YOLO] Confidence threshold: {self.conf_threshold}'
        )
        self.get_logger().info(
            '[YOLO] Ready. Waiting for inspection triggers...'
        )

    def _image_callback(self, msg: Image):
        """Sürekli kamera frame'lerini buffer'a koy."""
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest_image = cv_img
            self.latest_image_stamp = msg.header.stamp
        except Exception as e:
            self.get_logger().error(f'[YOLO] image_callback error: {e}')

    def _trigger_callback(self, msg: String):
        """Inspection tetiklendi — son frame üzerinde inference yap."""
        waypoint_name = msg.data
        self.get_logger().info(
            f'>>> [YOLO] Inspection trigger received: {waypoint_name}'
        )

        if self.latest_image is None:
            self.get_logger().warning(
                '[YOLO] No camera frame buffered yet — skipping inference'
            )
            self._publish_report(waypoint_name, [], status='NO_IMAGE')
            return

        # Inference timing
        t0 = time.time()
        results = self.model(
            self.latest_image,
            conf=self.conf_threshold,
            verbose=False
        )[0]
        inference_ms = (time.time() - t0) * 1000

        # Detection'ları topla
        detections = []
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            cls_id = int(box.cls[0])
            cls_name = self.model.names[cls_id]
            score = float(box.conf[0])
            detections.append({
                'class': cls_name,
                'confidence': round(score, 3),
                'bbox': [int(x1), int(y1), int(x2), int(y2)],
            })

        self.inference_count += 1
        self.get_logger().info(
            f'    [YOLO] Inference #{self.inference_count}: '
            f'{len(detections)} detection(s) in {inference_ms:.1f}ms'
        )
        for d in detections:
            self.get_logger().info(
                f'        {d["class"]:12s} conf={d["confidence"]:.3f}  '
                f'bbox={d["bbox"]}'
            )

        # Status belirle
        compliant_count = sum(1 for d in detections if d['class'] == 'Hardhat')
        violation_count = sum(1 for d in detections if d['class'] == 'NO-Hardhat')

        if len(detections) == 0:
            status = 'NO_DETECTION'
        elif violation_count > 0:
            status = 'VIOLATION'
        elif compliant_count > 0:
            status = 'COMPLIANT'
        else:
            status = 'UNKNOWN'

        # JSON rapor publish
        self._publish_report(
            waypoint_name, detections, status,
            inference_ms=round(inference_ms, 1),
            compliant_count=compliant_count,
            violation_count=violation_count,
        )

        # Annotated image publish
        self._publish_annotated_image(self.latest_image, detections)

    def _publish_report(self, waypoint, detections, status, **extra):
        """Yapısal JSON anomaly raporu yayınla."""
        report = {
            'timestamp': datetime.now(timezone.utc).isoformat(),
            'waypoint': waypoint,
            'status': status,
            'detection_count': len(detections),
            'detections': detections,
            **extra,
        }
        msg = String()
        msg.data = json.dumps(report, ensure_ascii=False)
        self.report_pub.publish(msg)
        self.get_logger().info(
            f'    [YOLO] Report published: status={status}, '
            f'compliant={extra.get("compliant_count", 0)}, '
            f'violation={extra.get("violation_count", 0)}'
        )

    def _publish_annotated_image(self, cv_img, detections):
        """Bbox'lı debug görüntüsü yayınla (RViz için)."""
        annotated = cv_img.copy()

        for d in detections:
            x1, y1, x2, y2 = d['bbox']
            cls_name = d['class']
            score = d['confidence']
            color = CLASS_COLORS.get(cls_name, (200, 200, 200))

            # Bbox
            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)

            # Label
            label = f"{cls_name} {score:.2f}"
            (tw, th), _ = cv2.getTextSize(
                label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
            )
            cv2.rectangle(
                annotated, (x1, y1 - th - 6), (x1 + tw + 4, y1),
                color, -1
            )
            cv2.putText(
                annotated, label, (x1 + 2, y1 - 4),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1
            )

        # ROS Image olarak yayınla
        try:
            ros_img = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            self.annotated_pub.publish(ros_img)
        except Exception as e:
            self.get_logger().error(
                f'[YOLO] annotated_image publish error: {e}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                f'[YOLO] Stopped by user. Total inferences: {node.inference_count}'
            )
    except FileNotFoundError as e:
        print(f'[YOLO] Fatal: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
