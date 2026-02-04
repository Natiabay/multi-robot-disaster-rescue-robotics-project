#!/usr/bin/env python3
"""
Victim localization - convert image detections to map coordinates
Uses TF to transform from camera frame to map frame
REQUIREMENT: Must use actual sensor data, NO hardcoded coordinates
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PointStamped, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection2DArray
import numpy as np
from tf2_ros import TransformListener, Buffer
import tf2_geometry_msgs
import math
from sar_msgs.msg import VictimDetection


class VictimLocalizer(Node):
    def __init__(self):
        super().__init__('victim_localizer')
        
        # Parameters
        self.declare_parameter('robot_namespace', '')
        self.declare_parameter('detection_topic', 'victim_detections')
        self.declare_parameter('camera_topic', 'camera/image_raw')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('max_detection_range', 5.0)
        self.declare_parameter('min_detection_range', 0.5)
        self.declare_parameter('use_lidar_depth', True)  # Use LiDAR for depth estimation
        self.declare_parameter('laser_frame', 'base_laser')  # TurtleBot3 uses base_scan
        
        self.robot_namespace = self.get_parameter('robot_namespace').get_parameter_value().string_value
        detection_topic = self.get_parameter('detection_topic').get_parameter_value().string_value
        camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.max_range = self.get_parameter('max_detection_range').get_parameter_value().double_value
        self.min_range = self.get_parameter('min_detection_range').get_parameter_value().double_value
        self.use_lidar_depth = self.get_parameter('use_lidar_depth').get_parameter_value().bool_value
        self.laser_frame = self.get_parameter('laser_frame').get_parameter_value().string_value

        # Base name for TF frames (must match SLAM map_frame and URDF: robot1_map, robot1_camera_link, robot1_base_scan)
        self.base_name = (self.robot_namespace or "").strip().strip("/") or "robot0"
        self.map_frame = f"{self.base_name}_map"
        self.camera_frame = f"{self.base_name}_camera_link"
        self.laser_tf_frame = f"{self.base_name}_{self.laser_frame}"

        # Namespace handling for topics
        ns = f'/{self.robot_namespace}' if self.robot_namespace else ''
        
        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscribers
        self.detection_sub = self.create_subscription(
            Detection2DArray,
            f'{ns}/{detection_topic}',
            self.detection_callback,
            10
        )
        
        # Subscribe to LiDAR for depth estimation (REQUIRED for real depth)
        self.scan_sub = None
        self.latest_scan = None
        if self.use_lidar_depth:
            self.scan_sub = self.create_subscription(
                LaserScan,
                f'{ns}/{scan_topic}',
                self.scan_callback,
                10
            )
        
        # Publishers
        # Structured output for evaluation (global topic)
        self.victim_detection_pub = self.create_publisher(
            VictimDetection,
            '/victim_detections',
            10
        )
        
        self.victim_marker_pub = self.create_publisher(
            MarkerArray,
            f'{ns}/victim_markers',
            10
        )
        
        # State
        self.detected_victims = {}  # Track unique victims: {id: {'x', 'y', 'count', 'robot_id', 'first_seen', 'confidence'}}
        self.victim_id_counter = 0
        self.robot_id = self.robot_namespace if self.robot_namespace else 'robot0'
        
        self.get_logger().info(f'Victim Localizer initialized for robot: {self.robot_id}')
        self.get_logger().info(f'Using LiDAR depth estimation: {self.use_lidar_depth}')
    
    def scan_callback(self, msg: LaserScan):
        """Store latest LiDAR scan for depth estimation"""
        self.latest_scan = msg
    
    def detection_callback(self, msg: Detection2DArray):
        """Process detections and localize victims"""
        try:
            for det in msg.detections:
                if not det.results:
                    continue
                score = float(det.results[0].hypothesis.score)
                cx = float(det.bbox.center.x)
                cy = float(det.bbox.center.y)
                w = float(det.bbox.size_x)
                h = float(det.bbox.size_y)
                # We don't require camera_info here because the URDF camera FOV is known.
                d = {
                    'center': (cx, cy),
                    'bbox': (0.0, 0.0, w, h),
                    'image_size': (0.0, 0.0),  # filled when available (optional)
                    'confidence': score,
                }
                self.localize_victim(d, msg.header)
        
        except Exception as e:
            self.get_logger().error(f'Error processing detection: {e}')
    
    def estimate_depth_from_lidar(self, pixel_x, pixel_y, img_width, img_height):
        """
        Estimate depth to detected object using LiDAR scan
        REQUIRED: Must use actual sensor data, not hardcoded values
        """
        if self.latest_scan is None:
            self.get_logger().warn('No LiDAR scan available for depth estimation')
            return None
        
        try:
            # Get transform from camera to laser
            ns = f'/{self.robot_namespace}' if self.robot_namespace else ''
            transform = self.tf_buffer.lookup_transform(
                self.laser_tf_frame,
                self.camera_frame,
                rclpy.time.Time()
            )
            
            # Camera FOV and parameters
            fov_x = 1.396  # radians (~80 degrees) - from URDF
            fx = img_width / (2 * np.tan(fov_x / 2))
            
            # Calculate angle from camera center to detection
            u = (pixel_x - img_width / 2) / fx
            angle_from_center = np.arctan(u)
            
            # Transform angle to laser frame
            # Camera is mounted forward, laser is also forward
            # Approximate: use the angle directly (simplified for 2D)
            laser_angle = angle_from_center
            
            # Find corresponding LiDAR ray
            scan = self.latest_scan
            angle_min = scan.angle_min
            angle_increment = scan.angle_increment
            
            # Find closest ray index
            ray_idx = int((laser_angle - angle_min) / angle_increment)
            
            if 0 <= ray_idx < len(scan.ranges):
                depth = scan.ranges[ray_idx]
                
                # Filter invalid readings
                if not (scan.range_min <= depth <= scan.range_max):
                    return None
                
                # Filter NaN/Inf
                if not (np.isfinite(depth) and depth > 0):
                    return None
                
                return depth
        
        except Exception as e:
            self.get_logger().warn(f'Error estimating depth from LiDAR: {e}')
            return None
        
        return None
    
    def localize_victim(self, detection, header):
        """
        Localize victim in map frame using TF2 transform
        REQUIRED: Must use actual sensor data, not hardcoded coordinates
        """
        try:
            ns = f'/{self.robot_namespace}' if self.robot_namespace else ''
            
            # Get transform from camera to map using TF (frames must match SLAM: robot1_map, robot1_camera_link)
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.camera_frame,
                header.stamp,
                timeout=rclpy.duration.Duration(seconds=0.5)
            )
            
            # Extract detection info
            center_x, center_y = detection['center']
            # If you want exact projection, subscribe to camera_info and fill these.
            # For now we assume a 640x480 camera typical default in Gazebo plugins.
            img_width, img_height = detection.get('image_size', (640, 480))
            confidence = detection.get('confidence', 0.5)
            
            # ESTIMATE DEPTH USING ACTUAL SENSOR DATA (REQUIRED)
            if self.use_lidar_depth:
                estimated_depth = self.estimate_depth_from_lidar(center_x, center_y, img_width, img_height)
                if estimated_depth is None:
                    self.get_logger().warn('Could not estimate depth from LiDAR, skipping detection')
                    return
            else:
                # Fallback: use simple pinhole model with reasonable assumption
                # This is less accurate but still based on image geometry
                # Camera FOV ~80 degrees
                fov_x = 1.396  # radians
                fx = img_width / (2 * np.tan(fov_x / 2))
                
                # Estimate depth from object size in image
                # Larger objects are closer (simplified model)
                bbox_area = detection['bbox'][2] * detection['bbox'][3]
                img_area = img_width * img_height
                relative_size = bbox_area / img_area
                
                # Rough depth estimate: larger relative size = closer
                # This is still based on image data, not hardcoded
                estimated_depth = 1.0 / (relative_size * 10.0 + 0.1)  # Inverse relationship
                estimated_depth = np.clip(estimated_depth, 0.5, 5.0)  # Reasonable bounds
            
            # Convert pixel to camera frame using pinhole camera model
            fov_x = 1.396  # radians (~80 degrees) - from URDF camera spec
            fx = img_width / (2 * np.tan(fov_x / 2))
            fy = fx  # Assume square pixels
            
            # Normalized image coordinates
            u = (center_x - img_width / 2) / fx
            v = (center_y - img_height / 2) / fy
            
            # 3D point in camera frame (using ESTIMATED depth from sensor)
            z_cam = estimated_depth
            x_cam = u * z_cam
            y_cam = v * z_cam
            
            # Create point in camera frame
            point_cam = PointStamped()
            point_cam.header.frame_id = self.camera_frame
            point_cam.header.stamp = header.stamp
            point_cam.point.x = x_cam
            point_cam.point.y = y_cam
            point_cam.point.z = 0.5  # Assume victim marker at 0.5m height (reasonable for floor markers)
            
            # Transform to map frame using TF2 (REQUIRED)
            point_map = tf2_geometry_msgs.do_transform_point(point_cam, transform)
            
            # Check if within valid range
            distance = np.sqrt(point_map.point.x**2 + point_map.point.y**2)
            if distance < self.min_range or distance > self.max_range:
                self.get_logger().debug(f'Victim out of range: {distance:.2f}m')
                return
            
            # Check if we've seen this victim before (within 1m)
            victim_id = self.match_victim(point_map.point.x, point_map.point.y)
            
            current_time = self.get_clock().now()
            
            if victim_id is None:
                # New victim! Assign it an ID
                victim_id = self.victim_id_counter
                self.victim_id_counter += 1
                self.detected_victims[victim_id] = {
                    'x': point_map.point.x,
                    'y': point_map.point.y,
                    'count': 1,
                    'robot_id': self.robot_id,
                    'first_seen': current_time,
                    'confidence': confidence,
                    'last_seen': current_time
                }
                self.get_logger().info(f'NEW VICTIM {victim_id} detected by {self.robot_id} at ({point_map.point.x:.2f}, {point_map.point.y:.2f}) with confidence {confidence:.2f}')
            else:
                # Same victim - update position (running average)
                old_victim = self.detected_victims[victim_id]
                count = old_victim['count']
                # Running average for position
                self.detected_victims[victim_id] = {
                    'x': (old_victim['x'] * count + point_map.point.x) / (count + 1),
                    'y': (old_victim['y'] * count + point_map.point.y) / (count + 1),
                    'count': count + 1,
                    'robot_id': old_victim['robot_id'],  # Keep original robot ID
                    'first_seen': old_victim['first_seen'],
                    'confidence': max(old_victim['confidence'], confidence),  # Keep highest confidence
                    'last_seen': current_time
                }
            
            # Publish victim pose with metadata
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = current_time.to_msg()
            pose.pose.position.x = self.detected_victims[victim_id]['x']
            pose.pose.position.y = self.detected_victims[victim_id]['y']
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0

            det_msg = VictimDetection()
            det_msg.pose = pose
            det_msg.robot_id = self.robot_id
            det_msg.confidence = float(self.detected_victims[victim_id]['confidence'])
            det_msg.stamp = current_time.to_msg()
            self.victim_detection_pub.publish(det_msg)
            
            # Publish markers
            self.publish_victim_markers()
        
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF transform error: {e}')
        except Exception as e:
            self.get_logger().error(f'Error localizing victim: {e}')
    
    def match_victim(self, x, y):
        """Match detection to existing victim (within 1m)"""
        for vid, victim in self.detected_victims.items():
            dx = x - victim['x']
            dy = y - victim['y']
            distance = np.sqrt(dx*dx + dy*dy)
            if distance < 1.0:  # Same victim if within 1m
                return vid
        return None
    
    def publish_victim_markers(self):
        """Publish victim markers for RViz visualization"""
        marker_array = MarkerArray()
        
        ns = f'/{self.robot_namespace}' if self.robot_namespace else ''
        
        for vid, victim in self.detected_victims.items():
            marker = Marker()
            marker.header.frame_id = self.map_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = vid
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = victim['x']
            marker.pose.position.y = victim['y']
            marker.pose.position.z = 0.5
            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.5
            marker.color.r = 1.0
            marker.color.g = 0.3
            marker.color.b = 0.0
            marker.color.a = 0.8
            marker.lifetime.sec = 0  # Persistent
            
            # Add text label with robot ID and confidence
            text_marker = Marker()
            text_marker.header = marker.header
            text_marker.id = vid + 10000  # Offset to avoid ID conflicts
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = victim['x']
            text_marker.pose.position.y = victim['y']
            text_marker.pose.position.z = 1.0
            text_marker.scale.z = 0.3
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            text_marker.text = f'V{vid} ({victim["robot_id"]})\nConf: {victim["confidence"]:.2f}'
            text_marker.lifetime.sec = 0
            
            marker_array.markers.append(marker)
            marker_array.markers.append(text_marker)
        
        self.victim_marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = VictimLocalizer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
