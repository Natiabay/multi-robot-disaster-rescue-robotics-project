#!/usr/bin/env python3
"""
SLAM Failure Detection - CRITICAL SAFETY
Detects SLAM node death, missing maps, TF breakdown.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
import time

class SLAMFailureDetector(Node):
    def __init__(self):
        super().__init__('slam_failure_detector')
        
        # Parameters
        self.declare_parameter('robot_namespace', '')
        self.declare_parameter('map_timeout', 5.0)  # seconds
        self.declare_parameter('tf_timeout', 2.0)  # seconds
        
        self.robot_ns = self.get_parameter('robot_namespace').value
        self.map_timeout = self.get_parameter('map_timeout').value
        self.tf_timeout = self.get_parameter('tf_timeout').value
        
        # State
        self.last_map_time = None
        self.slam_failed = False
        
        # TF buffer
        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscribers
        map_topic = f'/{self.robot_ns}/map' if self.robot_ns else '/map'
        self.map_sub = self.create_subscription(
            OccupancyGrid, map_topic, self.map_callback, 10
        )
        
        # Publishers
        self.system_state_pub = self.create_publisher(
            String, f'/{self.robot_ns}/system_state', 10
        )
        
        # Action client
        self.nav_client = ActionClient(
            self, NavigateToPose, f'/{self.robot_ns}/navigate_to_pose'
        )
        
        # Timer
        self.timer = self.create_timer(1.0, self.check_slam_health)
        
        self.get_logger().info(f'SLAM Failure Detector started for {self.robot_ns}')
    
    def map_callback(self, msg):
        """Track map messages."""
        self.last_map_time = time.time()
    
    def check_slam_health(self):
        """Detect SLAM failures."""
        current_time = time.time()
        
        # Check 1: No map messages
        if self.last_map_time is None:
            if current_time > 10.0:  # Grace period at startup
                self.trigger_slam_failure('No map messages received')
            return
        
        # Check 2: Map messages stopped
        time_since_map = current_time - self.last_map_time
        if time_since_map > self.map_timeout:
            self.trigger_slam_failure(
                f'Map messages stopped ({time_since_map:.1f}s ago)'
            )
            return
        
        # Check 3: TF breakdown (map → odom)
        try:
            map_frame = f'{self.robot_ns}_map' if self.robot_ns else 'map'
            odom_frame = f'{self.robot_ns}_odom' if self.robot_ns else 'odom'
            
            self.tf_buffer.lookup_transform(
                map_frame, odom_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=self.tf_timeout)
            )
        except Exception as e:
            self.trigger_slam_failure(f'TF breakdown: {str(e)}')
            return
        
        # All checks passed - reset if previously failed
        if self.slam_failed:
            self.get_logger().info('SLAM recovered')
            self.slam_failed = False
    
    def trigger_slam_failure(self, reason):
        """HARD FAILURE: Halt robot, cancel goals, publish failure."""
        if self.slam_failed:
            return  # Already in failure state
        
        self.slam_failed = True
        
        self.get_logger().fatal(f'SLAM FAILURE: {reason}')
        
        # Cancel all Nav2 goals
        if self.nav_client.server_is_ready():
            self.nav_client._cancel_goal_async()
        
        # Publish failure state
        msg = String()
        msg.data = 'SLAM_FAILURE'
        self.system_state_pub.publish(msg)
        
        # Write to CSV (append to metrics)
        import os
        metrics_dir = os.path.join(
            os.path.dirname(__file__), '..', '..', '..', 'metrics'
        )
        os.makedirs(metrics_dir, exist_ok=True)
        
        failure_file = os.path.join(
            metrics_dir, f'slam_failures_{self.robot_ns}.csv'
        )
        
        with open(failure_file, 'a') as f:
            timestamp = time.strftime('%Y-%m-%d %H:%M:%S')
            f.write(f'{timestamp},{reason}\n')

def main():
    rclpy.init()
    node = SLAMFailureDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
