#!/usr/bin/env python3
"""
Nav2 Goal Bridge - Connects exploration algorithms to Nav2
Subscribes to /goal_pose topic and sends goals to Nav2 navigate_to_pose action server
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
import tf2_ros


class Nav2GoalBridge(Node):
    def __init__(self):
        super().__init__('nav2_goal_bridge')
        
        # Parameters
        self.declare_parameter('robot_namespace', '')
        self.declare_parameter('goal_tolerance', 0.5)
        
        self.robot_namespace = self.get_parameter('robot_namespace').get_parameter_value().string_value
        self.goal_tolerance = self.get_parameter('goal_tolerance').get_parameter_value().double_value
        
        # Namespace handling
        ns = f'/{self.robot_namespace}' if self.robot_namespace else ''
        
        # Subscribers: rescue goals (priority) and exploration goals
        self.rescue_goal_sub = self.create_subscription(
            PoseStamped,
            f'{ns}/rescue_goal_pose',
            self.rescue_goal_callback,
            10
        )
        self.goal_sub = self.create_subscription(
            PoseStamped,
            f'{ns}/goal_pose',
            self.goal_callback,
            10
        )

        # HARD HALT input (from safety monitor)
        self.halt_sub = self.create_subscription(
            Bool,
            f'{ns}/halt',
            self.halt_callback,
            10
        )
        
        # Nav2 action client
        action_name = f'{ns}/navigate_to_pose' if ns else '/navigate_to_pose'
        self.nav2_client = ActionClient(self, NavigateToPose, action_name)

        # Publishers for metrics: goal success / failure
        self.goal_reached_pub = self.create_publisher(Bool, f'{ns}/goal_reached', 10)
        self.goal_failed_pub = self.create_publisher(Bool, f'{ns}/goal_failed', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        
        # TF buffer for coordinate transforms
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # State
        self.current_goal_handle = None
        self.waiting_for_server = False
        self.last_rescue_goal_time = 0.0  # sim time of last rescue goal (priority window)
        self.rescue_priority_sec = 25.0  # ignore exploration goals for this long after rescue
        
        self.get_logger().info(f'Nav2 Goal Bridge initialized for namespace: {ns}')
        self.get_logger().info(f'Waiting for Nav2 action server: {action_name}')
        
        # Wait for Nav2 server
        self.wait_for_nav2_server()

    def halt_callback(self, msg: Bool):
        """Immediate safety halt: cancel goals + zero cmd_vel."""
        if not msg.data:
            return
        try:
            self.cmd_vel_pub.publish(Twist())
        except Exception:
            pass
        try:
            if self.current_goal_handle is not None:
                self.current_goal_handle.cancel_goal_async()
            else:
                if self.nav2_client.wait_for_server(timeout_sec=0.1):
                    self.nav2_client.cancel_all_goals_async()
        except Exception:
            pass
    
    def wait_for_nav2_server(self):
        """Wait for Nav2 action server to be available"""
        self.get_logger().info('Waiting for Nav2 action server...')
        self.waiting_for_server = True
        
        # Check periodically
        self.server_timer = self.create_timer(1.0, self.check_nav2_server)
    
    def check_nav2_server(self):
        """Check if Nav2 server is available"""
        if self.nav2_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().info('Nav2 action server is ready!')
            self.waiting_for_server = False
            self.server_timer.cancel()
    
    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def rescue_goal_callback(self, msg: PoseStamped):
        """Rescue goal (approach victim at safe distance) — always send."""
        self.last_rescue_goal_time = self._now_sec()
        self._send_goal(msg, is_rescue=True)

    def goal_callback(self, msg: PoseStamped):
        """Handle incoming goal from exploration (skip if recently sent rescue goal)."""
        if self._now_sec() - self.last_rescue_goal_time < self.rescue_priority_sec:
            self.get_logger().debug('Skipping exploration goal (rescue priority window)')
            return
        self._send_goal(msg, is_rescue=False)

    def _send_goal(self, msg: PoseStamped, is_rescue: bool = False):
        """Send goal to Nav2."""
        if self.waiting_for_server:
            self.get_logger().warn('Nav2 server not ready, ignoring goal')
            return
        if not self.nav2_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('Nav2 server not available, ignoring goal')
            return
        if self.current_goal_handle is not None:
            self.get_logger().info('Cancelling previous goal')
            self.current_goal_handle.cancel_goal_async()
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg
        label = 'Rescue' if is_rescue else 'Exploration'
        self.get_logger().info(f'{label} goal to Nav2: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})')
        send_goal_future = self.nav2_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        """Handle response from Nav2"""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2')
            self.current_goal_handle = None
            return
        
        self.get_logger().info('Goal accepted by Nav2, navigating...')
        self.current_goal_handle = goal_handle
        
        # Get result
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)
    
    def feedback_callback(self, feedback_msg):
        """Handle feedback from Nav2"""
        feedback = feedback_msg.feedback
        # Can log progress if needed
        # self.get_logger().info(f'Distance remaining: {feedback.distance_remaining:.2f}m')
        pass
    
    def goal_result_callback(self, future):
        """Handle goal result from Nav2; publish goal_reached / goal_failed for metrics."""
        result = future.result().result
        status = future.result().status

        msg = Bool()
        msg.data = True
        if status == 4:  # SUCCEEDED
            self.get_logger().info('Goal reached successfully!')
            self.goal_reached_pub.publish(msg)
        elif status == 2:  # CANCELED
            self.get_logger().info('Goal was canceled')
            msg.data = False
            self.goal_failed_pub.publish(msg)
        else:
            self.get_logger().warn(f'Goal failed with status: {status}')
            msg.data = False
            self.goal_failed_pub.publish(msg)

        self.current_goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = Nav2GoalBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

