#!/usr/bin/env python3
"""
Rescue approach: when a victim is detected, send a Nav2 goal at safe_rescue_distance
from the victim (so the robot approaches and stops at a safe distance).
Publishes to /robot_id/rescue_goal_pose (priority over exploration goals).
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sar_msgs.msg import VictimDetection
from tf2_ros import Buffer, TransformListener


class RescueApproach(Node):
    def __init__(self):
        super().__init__("rescue_approach")

        self.declare_parameter("use_sim_time", False)
        self.declare_parameter("safe_rescue_distance", 0.8)
        self.declare_parameter("min_confidence", 0.5)
        self.declare_parameter("cooldown_sec", 15.0)  # avoid re-sending to same victim

        self.safe_rescue_distance = self.get_parameter("safe_rescue_distance").get_parameter_value().double_value
        self.min_confidence = self.get_parameter("min_confidence").get_parameter_value().double_value
        self.cooldown_sec = self.get_parameter("cooldown_sec").get_parameter_value().double_value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.victim_sub = self.create_subscription(
            VictimDetection,
            "/victim_detections",
            self.victim_callback,
            10,
        )

        self.rescue_goal_pub_1 = self.create_publisher(PoseStamped, "/robot1/rescue_goal_pose", 10)
        self.rescue_goal_pub_2 = self.create_publisher(PoseStamped, "/robot2/rescue_goal_pose", 10)
        self.victim_found_pub = self.create_publisher(PoseStamped, "/victim_found", 10)
        self.victim_found_robot_pub = self.create_publisher(String, "/victim_found_robot_id", 10)

        self.last_victim_goals = {}  # (x, y) -> time; skip if same area recently
        self.get_logger().info(
            f"Rescue approach: safe_rescue_distance={self.safe_rescue_distance}, min_confidence={self.min_confidence}"
        )

    def victim_callback(self, msg: VictimDetection):
        if msg.confidence < self.min_confidence:
            return
        pose = msg.pose
        vx = pose.pose.position.x
        vy = pose.pose.position.y
        robot_id = (msg.robot_id or "").strip().strip("/")
        if not robot_id or robot_id not in ("robot1", "robot2"):
            return

        now = self.get_clock().now()
        key = (round(vx, 1), round(vy, 1))
        if key in self.last_victim_goals:
            t = self.last_victim_goals[key]
            if (now.nanoseconds * 1e-9 - t) < self.cooldown_sec:
                return

        try:
            # Nav2 uses global_frame robot1_map / robot2_map (no slash)
            map_frame = f"{robot_id}_map"
            base_frame = f"{robot_id}_base_footprint"
            transform = self.tf_buffer.lookup_transform(
                map_frame,
                base_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5),
            )
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed for {robot_id}: {e}")
            return

        rx = transform.transform.translation.x
        ry = transform.transform.translation.y
        dx = rx - vx
        dy = ry - vy
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return
        dx /= dist
        dy /= dist
        goal_x = vx + dx * self.safe_rescue_distance
        goal_y = vy + dy * self.safe_rescue_distance

        out = PoseStamped()
        out.header.stamp = now.to_msg()
        out.header.frame_id = map_frame
        out.pose.position.x = goal_x
        out.pose.position.y = goal_y
        out.pose.position.z = 0.0
        out.pose.orientation.w = 1.0

        victim_pose = PoseStamped()
        victim_pose.header = out.header
        victim_pose.pose.position.x = vx
        victim_pose.pose.position.y = vy
        victim_pose.pose.position.z = 0.0
        victim_pose.pose.orientation.w = 1.0
        self.victim_found_pub.publish(victim_pose)
        self.victim_found_robot_pub.publish(String(data=robot_id))

        if robot_id == "robot1":
            self.rescue_goal_pub_1.publish(out)
            self.get_logger().info(
                f"Rescue goal for robot1 at ({goal_x:.2f}, {goal_y:.2f}) (safe distance {self.safe_rescue_distance}m from victim)"
            )
            self.last_victim_goals[key] = now.nanoseconds * 1e-9
        elif robot_id == "robot2":
            self.rescue_goal_pub_2.publish(out)
            self.get_logger().info(
                f"Rescue goal for robot2 at ({goal_x:.2f}, {goal_y:.2f}) (safe distance {self.safe_rescue_distance}m from victim)"
            )
            self.last_victim_goals[key] = now.nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = RescueApproach()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
