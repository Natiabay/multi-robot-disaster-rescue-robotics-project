#!/usr/bin/env python3
"""
OpenCV-based victim detection using simulated visual markers (orange/red).
Publishes vision_msgs/Detection2DArray (bbox, confidence) for the localizer.
Optionally publishes annotated image for debugging.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray, Detection2D, BoundingBox2D, ObjectHypothesisWithPose
from geometry_msgs.msg import Pose2D
from cv_bridge import CvBridge
import cv2
import numpy as np


class VictimDetector(Node):
    def __init__(self):
        super().__init__("victim_detector")

        self.declare_parameter("robot_namespace", "")
        self.declare_parameter("camera_topic", "camera/image_raw")
        self.declare_parameter("min_detection_area", 100)
        self.declare_parameter("detection_confidence_threshold", 0.5)
        self.declare_parameter("publish_annotated_image", True)
        self.declare_parameter("image_watchdog_timeout_sec", 1.0)

        self.robot_namespace = self.get_parameter("robot_namespace").get_parameter_value().string_value
        camera_topic = self.get_parameter("camera_topic").get_parameter_value().string_value
        self.min_area = self.get_parameter("min_detection_area").get_parameter_value().integer_value
        self.confidence_threshold = self.get_parameter("detection_confidence_threshold").get_parameter_value().double_value
        self.publish_annotated = self.get_parameter("publish_annotated_image").get_parameter_value().bool_value
        self.image_timeout = self.get_parameter("image_watchdog_timeout_sec").get_parameter_value().double_value

        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image, f"{ns}/{camera_topic}", self.image_callback, 10
        )
        self.detection_pub = self.create_publisher(
            Detection2DArray, f"{ns}/victim_detections", 10
        )
        if self.publish_annotated:
            self.annotated_pub = self.create_publisher(
                Image, f"{ns}/victim_detections_image", 10
            )
        else:
            self.annotated_pub = None

        # Camera-dependent detection proof: watchdog publishes ZERO detections if camera stops
        self.last_image_time = None
        self.watchdog_timer = self.create_timer(0.2, self._watchdog_tick)

        self.get_logger().info(f"Victim Detector initialized for namespace: {ns}")

    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds * 1e-9)

    def image_callback(self, msg):
        try:
            self.last_image_time = self._now()
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            detections = self.detect_victims(cv_image)

            arr = Detection2DArray()
            arr.header = msg.header
            for det in detections:
                d = Detection2D()
                d.header = msg.header
                d.bbox = BoundingBox2D()
                d.bbox.center = Pose2D()
                d.bbox.center.x = float(det["center"][0])
                d.bbox.center.y = float(det["center"][1])
                d.bbox.size_x = float(det["bbox"][2])
                d.bbox.size_y = float(det["bbox"][3])
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = "victim"
                hyp.hypothesis.score = det["confidence"]
                d.results = [hyp]
                arr.detections.append(d)
            self.detection_pub.publish(arr)

            if self.annotated_pub and detections:
                annotated = self.draw_detections(cv_image.copy(), detections)
                out_msg = self.bridge.cv2_to_imgmsg(annotated, "bgr8")
                out_msg.header = msg.header
                self.annotated_pub.publish(out_msg)
            if detections:
                self.get_logger().info(f"Detected {len(detections)} victim(s)")
        except Exception as e:
            self.get_logger().error(f"Error in image callback: {e}")

    def _watchdog_tick(self) -> None:
        now = self._now()
        if self.last_image_time is None or (now - self.last_image_time) > self.image_timeout:
            empty = Detection2DArray()
            empty.header.stamp = self.get_clock().now().to_msg()
            self.detection_pub.publish(empty)

    def detect_victims(self, image):
        detections = []
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lower1 = np.array([0, 100, 100])
        upper1 = np.array([25, 255, 255])
        lower2 = np.array([0, 100, 100])
        upper2 = np.array([30, 255, 255])
        mask1 = cv2.inRange(hsv, lower1, upper1)
        mask2 = cv2.inRange(hsv, lower2, upper2)
        mask = cv2.bitwise_or(mask1, mask2)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            center_x = x + w / 2
            center_y = y + h / 2
            perimeter = cv2.arcLength(contour, True)
            circularity = (4 * np.pi * area / (perimeter * perimeter)) if perimeter > 0 else 0.0
            max_area = image.shape[0] * image.shape[1] * 0.1
            area_score = min(area / max_area, 1.0)
            confidence = 0.7 * area_score + 0.3 * circularity
            if confidence >= self.confidence_threshold:
                detections.append({
                    "center": (center_x, center_y),
                    "bbox": (x, y, w, h),
                    "area": area,
                    "confidence": confidence,
                    "contour": contour,
                })
        return detections

    def draw_detections(self, image, detections):
        for det in detections:
            x, y, w, h = det["bbox"]
            cx, cy = det["center"]
            cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(image, (int(cx), int(cy)), 5, (0, 255, 0), -1)
            cv2.putText(
                image, f"Victim: {det['confidence']:.2f}", (x, y - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2
            )
        return image


def main(args=None):
    rclpy.init(args=args)
    node = VictimDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
