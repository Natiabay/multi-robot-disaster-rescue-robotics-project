#!/usr/bin/env python3
"""
ArUco Marker-Based Victim Detector for SAR Robots
Detects human victims using ArUco markers visible in camera images.
NO HARDCODED POSITIONS - detection is purely vision-based.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import cv2
import numpy as np
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose
import tf2_ros

class ArucoVictimDetector(Node):
    def __init__(self):
        super().__init__('aruco_victim_detector')
        
        # Parameters
        self.declare_parameter('robot_namespace', 'robot1')
        self.declare_parameter('use_sim_time', True)
        
        self.robot_namespace = self.get_parameter('robot_namespace').value
        
        # ArUco dictionary and detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        
        # CV Bridge
        self.bridge = CvBridge()
        
        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Detected victims tracking (to avoid duplicate detections)
        self.detected_victims = set()
        
        # Camera intrinsics (TurtleBot3 Waffle Pi camera)
        self.camera_matrix = np.array([
            [554.254691191187, 0.0, 320.5],
            [0.0, 554.254691191187, 240.5],
            [0.0, 0.0, 1.0]
        ])
        self.dist_coeffs = np.zeros((4, 1))
        
        # ArUco marker size in meters (30cm x 30cm)
        self.marker_size = 0.30
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            f'/{self.robot_namespace}/camera/image_raw',
            self.image_callback,
            10
        )
        
        # Publishers
        self.victim_pose_pub = self.create_publisher(
            PoseStamped,
            f'/{self.robot_namespace}/detected_victims',
            10
        )
        
        self.marker_pub = self.create_publisher(
            Marker,
            f'/{self.robot_namespace}/victim_markers',
            10
        )
        
        self.get_logger().info(f'ArUco Victim Detector initialized for {self.robot_namespace}')
        self.get_logger().info('Waiting for camera images...')
    
    def image_callback(self, msg):
        """Process camera image and detect ArUco markers"""
        try:
            # Convert ROS Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Detect ArUco markers
            corners, ids, rejected = self.aruco_detector.detectMarkers(cv_image)
            
            if ids is not None and len(ids) > 0:
                # Estimate pose of each detected marker
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners, self.marker_size, self.camera_matrix, self.dist_coeffs
                )
                
                for i, marker_id in enumerate(ids):
                    marker_id = int(marker_id[0])
                    
                    # Only process victim markers (ID 1 and 2)
                    if marker_id in [1, 2]:
                        # Check if already detected
                        if marker_id not in self.detected_victims:
                            self.process_victim_detection(marker_id, tvecs[i][0], rvecs[i][0], msg.header.stamp)
                            self.detected_victims.add(marker_id)
                            self.get_logger().info(f'NEW VICTIM DETECTED: Marker ID {marker_id}')
                        else:
                            # Update position for already detected victim
                            self.process_victim_detection(marker_id, tvecs[i][0], rvecs[i][0], msg.header.stamp)
        
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')
    
    def process_victim_detection(self, marker_id, tvec, rvec, timestamp):
        """Process detected victim marker and publish pose"""
        try:
            # Create pose in camera frame
            victim_pose = PoseStamped()
            victim_pose.header.stamp = timestamp
            victim_pose.header.frame_id = f'{self.robot_namespace}_camera_optical_link'
            
            # Position from translation vector
            victim_pose.pose.position.x = float(tvec[0])
            victim_pose.pose.position.y = float(tvec[1])
            victim_pose.pose.position.z = float(tvec[2])
            
            # Orientation (simplified - just identity)
            victim_pose.pose.orientation.w = 1.0
            
            # Transform to map frame
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map',
                    victim_pose.header.frame_id,
                    timestamp,
                    timeout=rclpy.duration.Duration(seconds=1.0)
                )
                
                victim_pose_map = do_transform_pose(victim_pose.pose, transform)
                
                # Create PoseStamped in map frame
                victim_pose_map_stamped = PoseStamped()
                victim_pose_map_stamped.header.stamp = timestamp
                victim_pose_map_stamped.header.frame_id = 'map'
                victim_pose_map_stamped.pose = victim_pose_map
                
                # Publish victim pose
                self.victim_pose_pub.publish(victim_pose_map_stamped)
                
                # Publish visualization marker
                self.publish_victim_marker(marker_id, victim_pose_map_stamped)
                
                self.get_logger().info(
                    f'Victim {marker_id} at map position: '
                    f'x={victim_pose_map.position.x:.2f}, '
                    f'y={victim_pose_map.position.y:.2f}, '
                    f'z={victim_pose_map.position.z:.2f}'
                )
                
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                    tf2_ros.ExtrapolationException) as e:
                self.get_logger().warn(f'TF transform failed: {str(e)}')
        
        except Exception as e:
            self.get_logger().error(f'Error processing victim detection: {str(e)}')
    
    def publish_victim_marker(self, marker_id, pose_stamped):
        """Publish RViz marker for detected victim"""
        marker = Marker()
        marker.header = pose_stamped.header
        marker.ns = 'victims'
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        marker.pose = pose_stamped.pose
        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.5
        
        # Color based on marker ID
        if marker_id == 1:
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
        else:
            marker.color.r = 1.0
            marker.color.g = 0.5
            marker.color.b = 0.0
        marker.color.a = 0.8
        
        marker.lifetime = rclpy.duration.Duration(seconds=0).to_msg()  # Permanent
        
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoVictimDetector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
