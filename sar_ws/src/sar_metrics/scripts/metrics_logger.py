#!/usr/bin/env python3
"""
Metrics logger for algorithm comparison.
Logs to CSV: time to first/all victim detections, explored area %, path length,
goal success rate, collision/near-collision count. Fair comparison (same initial conditions).
"""

import csv
import os
import time
from datetime import datetime
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener
from gazebo_msgs.msg import ContactsState
from sar_msgs.msg import VictimDetection


class MetricsLogger(Node):
    def __init__(self):
        super().__init__("metrics_logger")

        self.declare_parameter("robot_namespace", "")
        self.declare_parameter("algorithm_name", "unknown")
        self.declare_parameter("output_dir", "metrics")
        self.declare_parameter("total_victims", 0)
        self.declare_parameter("near_collision_range", 0.25)
        self.declare_parameter("use_sim_time", True)

        self.robot_namespace = self.get_parameter("robot_namespace").get_parameter_value().string_value
        self.algorithm_name = self.get_parameter("algorithm_name").get_parameter_value().string_value
        output_dir = self.get_parameter("output_dir").get_parameter_value().string_value
        self.total_victims = self.get_parameter("total_victims").get_parameter_value().integer_value
        self.near_collision_range = self.get_parameter("near_collision_range").get_parameter_value().double_value
        self.use_sim_time = self.get_parameter("use_sim_time").get_parameter_value().bool_value

        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        os.makedirs(output_dir, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = os.path.join(output_dir, f"metrics_{self.algorithm_name}_{self.robot_namespace}_{timestamp}.csv")
        self.csv_file = open(filename, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "timestamp", "sim_time_sec", "wall_time_sec",
            "coverage_percent", "path_length", "goals_sent", "goals_reached", "goals_failed",
            "goal_success_rate", "victims_detected", "time_first_victim_sec", "time_all_victims_sec",
            "near_collision_count", "collision_count", "robot_x", "robot_y",
        ])
        self.csv_file.flush()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_sub = self.create_subscription(
            OccupancyGrid, f"{ns}/map", self._map_cb, 10
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, f"{ns}/goal_pose", self._goal_cb, 10
        )
        self.goal_reached_sub = self.create_subscription(
            Bool, f"{ns}/goal_reached", self._goal_reached_cb, 10
        )
        self.goal_failed_sub = self.create_subscription(
            Bool, f"{ns}/goal_failed", self._goal_failed_cb, 10
        )
        self.victim_sub = self.create_subscription(
            VictimDetection, "/victim_detections", self._victim_cb, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, f"{ns}/scan", self._scan_cb, 10
        )
        self.contact_sub = self.create_subscription(
            ContactsState, f"{ns}/contacts", self._contact_cb, 10
        )
        self.clock_sub = None
        if self.use_sim_time:
            self.clock_sub = self.create_subscription(
                Clock, "/clock", self._clock_cb, 10
            )

        self._map_data = None
        self._map_resolution = 0.05
        self._map_origin_x = 0.0
        self._map_origin_y = 0.0
        self._map_width = 0
        self._map_height = 0
        self._sim_time_sec = 0.0
        self._start_wall = time.time()
        self._goals_sent = 0
        self._goals_reached = 0
        self._goals_failed = 0
        self._victims_detected = set()
        self._time_first_victim_sec: Optional[float] = None
        self._time_all_victims_sec: Optional[float] = None
        self._path_length = 0.0
        self._last_pose: Optional[tuple] = None
        self._visited_cells = set()
        self._near_collision_count = 0
        self._collision_count = 0
        self._last_scan_min_range: Optional[float] = None

        self._log_timer = self.create_timer(1.0, self._log_metrics)
        self.get_logger().info(f"Metrics logger saving to {filename}")

    def _clock_cb(self, msg: Clock) -> None:
        t = msg.clock
        self._sim_time_sec = t.sec + t.nanosec * 1e-9

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._map_data = np.array(msg.data).reshape((msg.info.height, msg.info.width))
        self._map_resolution = msg.info.resolution
        self._map_origin_x = msg.info.origin.position.x
        self._map_origin_y = msg.info.origin.position.y
        self._map_width = msg.info.width
        self._map_height = msg.info.height

    def _goal_cb(self, msg: PoseStamped) -> None:
        self._goals_sent += 1

    def _goal_reached_cb(self, msg: Bool) -> None:
        if msg.data:
            self._goals_reached += 1

    def _goal_failed_cb(self, msg: Bool) -> None:
        if not msg.data:
            self._goals_failed += 1

    def _victim_cb(self, msg: VictimDetection) -> None:
        # Per-robot accounting (global detections topic)
        if msg.robot_id != self.robot_namespace:
            return
        # Count unique victims by pose (rounded)
        key = (round(msg.pose.pose.position.x, 2), round(msg.pose.pose.position.y, 2))
        if key not in self._victims_detected:
            self._victims_detected.add(key)
            if self._time_first_victim_sec is None:
                self._time_first_victim_sec = self._sim_time_sec
            if self.total_victims > 0 and len(self._victims_detected) >= self.total_victims:
                self._time_all_victims_sec = self._sim_time_sec

    def _contact_cb(self, msg: ContactsState) -> None:
        if msg.states:
            self._collision_count += 1

    def _scan_cb(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if r and msg.range_min <= r <= msg.range_max]
        if not valid:
            return
        mn = min(valid)
        self._last_scan_min_range = mn
        if mn < self.near_collision_range:
            self._near_collision_count += 1

    def _get_robot_pose(self) -> Optional[tuple]:
        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        try:
            t = self.tf_buffer.lookup_transform(
                f"{ns}/map", f"{ns}/base_link", rclpy.time.Time()
            )
            x = t.transform.translation.x
            y = t.transform.translation.y
            if self._last_pose:
                dx = x - self._last_pose[0]
                dy = y - self._last_pose[1]
                self._path_length += (dx * dx + dy * dy) ** 0.5
            self._last_pose = (x, y)
            mx = int((x - self._map_origin_x) / self._map_resolution)
            my = int((y - self._map_origin_y) / self._map_resolution)
            self._visited_cells.add((mx, my))
            return (x, y)
        except Exception:
            return None

    def _coverage_percent(self) -> float:
        if self._map_data is None:
            return 0.0
        total_free = 0
        explored = 0
        for y in range(self._map_height):
            for x in range(self._map_width):
                if self._map_data[y, x] == 0:
                    total_free += 1
                    if (x, y) in self._visited_cells:
                        explored += 1
        return (explored / total_free * 100.0) if total_free else 0.0

    def _goal_success_rate(self) -> float:
        total = self._goals_reached + self._goals_failed
        if total == 0:
            return 0.0
        return self._goals_reached / total * 100.0

    def _log_metrics(self) -> None:
        pose = self._get_robot_pose()
        if pose is None:
            return
        x, y = pose
        wall_sec = time.time() - self._start_wall
        cov = self._coverage_percent()
        rate = self._goal_success_rate()
        t_first = self._time_first_victim_sec if self._time_first_victim_sec is not None else -1.0
        t_all = self._time_all_victims_sec if self._time_all_victims_sec is not None else -1.0
        self.csv_writer.writerow([
            datetime.now().isoformat(),
            f"{self._sim_time_sec:.2f}",
            f"{wall_sec:.2f}",
            f"{cov:.2f}",
            f"{self._path_length:.2f}",
            self._goals_sent,
            self._goals_reached,
            self._goals_failed,
            f"{rate:.2f}",
            len(self._victims_detected),
            f"{t_first:.2f}" if t_first >= 0 else "",
            f"{t_all:.2f}" if t_all >= 0 else "",
            self._near_collision_count,
            self._collision_count,
            f"{x:.2f}",
            f"{y:.2f}",
        ])
        self.csv_file.flush()

    def destroy_node(self):
        self.csv_file.close()
        self.get_logger().info("Metrics logging complete")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
