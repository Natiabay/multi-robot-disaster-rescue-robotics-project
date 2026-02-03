#!/usr/bin/env python3
"""
Hard autonomy + SLAM failure enforcement.

Per-robot monitor that:
- hashes the occupancy grid
- detects map staleness
- detects SLAM failures (node death, no map messages, TF breakdown map->odom)
- cancels Nav2 goals, halts robot, disables exploration
- publishes /system_state and logs failure to CSV
"""

from __future__ import annotations

import csv
import os
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener
from gazebo_msgs.msg import ContactsState


STATE_OK = "OK"
STATE_STALLED = "STALLED"
STATE_SLAM_FAILURE = "SLAM_FAILURE"
STATE_COLLISION = "COLLISION"
STATE_SYSTEM_ERROR = "SYSTEM_ERROR"


@dataclass
class FailureEvent:
    stamp_sec: float
    robot_id: str
    system_state: str
    reason: str


class MapHealthMonitor(Node):
    def __init__(self) -> None:
        super().__init__("map_health_monitor")

        self.declare_parameter("robot_namespace", "robot1")
        self.declare_parameter("map_topic", "map")
        self.declare_parameter("stale_timeout_sec", 8.0)
        self.declare_parameter("tf_timeout_sec", 0.5)
        self.declare_parameter("slam_node_name", "slam_toolbox")
        self.declare_parameter("log_dir", "results")

        self.robot_ns = self.get_parameter("robot_namespace").get_parameter_value().string_value
        self.map_topic = self.get_parameter("map_topic").get_parameter_value().string_value
        self.stale_timeout_sec = self.get_parameter("stale_timeout_sec").get_parameter_value().double_value
        self.tf_timeout_sec = self.get_parameter("tf_timeout_sec").get_parameter_value().double_value
        self.slam_node_name = self.get_parameter("slam_node_name").get_parameter_value().string_value
        self.log_dir = self.get_parameter("log_dir").get_parameter_value().string_value

        ns = f"/{self.robot_ns}"

        # Inputs
        self.map_sub = self.create_subscription(
            OccupancyGrid, f"{ns}/{self.map_topic}", self._map_cb, 10
        )
        self.contact_sub = self.create_subscription(
            ContactsState, f"{ns}/contacts", self._contact_cb, 10
        )

        # Enforcement outputs
        self.system_state_pub = self.create_publisher(String, "/system_state", 10)
        self.halt_pub = self.create_publisher(Bool, f"{ns}/halt", 10)
        self.exploration_enable_pub = self.create_publisher(Bool, f"{ns}/exploration_enabled", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)

        # Nav2 cancel (force)
        self.nav2_client = ActionClient(self, NavigateToPose, f"{ns}/navigate_to_pose")
        self._current_state = STATE_OK

        # TF (map->odom must exist)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Map staleness tracking
        self._last_map_stamp: Optional[float] = None
        self._last_hash: Optional[int] = None
        self._collision_seen = False

        # Failure log
        os.makedirs(self.log_dir, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._csv_path = os.path.join(self.log_dir, f"failure_events_{self.robot_ns}_{ts}.csv")
        self._csv = open(self._csv_path, "w", newline="")
        self._writer = csv.writer(self._csv)
        self._writer.writerow(["stamp_sec", "robot_id", "system_state", "reason"])
        self._csv.flush()

        self._tick = self.create_timer(0.5, self._monitor_tick)
        self.get_logger().info(f"MapHealthMonitor active for {self.robot_ns} logging to {self._csv_path}")

    def _publish_state(self, state: str, reason: str) -> None:
        if self._current_state == state:
            return
        self._current_state = state
        msg = String()
        msg.data = state
        self.system_state_pub.publish(msg)
        self._writer.writerow([f"{self._now():.3f}", self.robot_ns, state, reason])
        self._csv.flush()

    def _now(self) -> float:
        t = self.get_clock().now().nanoseconds * 1e-9
        return float(t)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        arr_hash = hash(bytes(msg.data))
        now = self._now()
        if self._last_hash is None or arr_hash != self._last_hash:
            self._last_hash = arr_hash
            self._last_map_stamp = now

    def _contact_cb(self, msg: ContactsState) -> None:
        if msg.states:
            self._collision_seen = True

    def _slam_node_alive(self) -> bool:
        # Node death detection via graph introspection (namespaced)
        try:
            nodes = self.get_node_names_and_namespaces()
            for name, namespace in nodes:
                if namespace.strip("/") == self.robot_ns and name == self.slam_node_name:
                    return True
            return False
        except Exception:
            return False

    def _tf_ok(self) -> bool:
        ns = f"/{self.robot_ns}"
        try:
            self.tf_buffer.lookup_transform(
                f"{ns}/map", f"{ns}/odom", rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=self.tf_timeout_sec)
            )
            return True
        except Exception:
            return False

    def _halt_everything(self) -> None:
        # Disable exploration
        b = Bool()
        b.data = False
        self.exploration_enable_pub.publish(b)
        # Halt flag
        h = Bool()
        h.data = True
        self.halt_pub.publish(h)
        # Stop motion immediately
        z = Twist()
        self.cmd_vel_pub.publish(z)
        # Cancel Nav2 goal (best-effort)
        if self.nav2_client.wait_for_server(timeout_sec=0.1):
            self.nav2_client.cancel_all_goals_async()

    def _monitor_tick(self) -> None:
        now = self._now()

        # REAL collision detection: immediate hard stop
        if self._collision_seen:
            self._halt_everything()
            self._publish_state(STATE_COLLISION, "contact sensor triggered")
            return

        # SLAM failures
        if not self._slam_node_alive():
            self._halt_everything()
            self._publish_state(STATE_SLAM_FAILURE, "slam_toolbox node not alive")
            return

        if self._last_map_stamp is None:
            self._halt_everything()
            self._publish_state(STATE_SLAM_FAILURE, "no map messages received")
            return

        if not self._tf_ok():
            self._halt_everything()
            self._publish_state(STATE_SLAM_FAILURE, "TF breakdown: map->odom missing")
            return

        # Map staleness (hard autonomy rule)
        age = now - self._last_map_stamp
        if age > self.stale_timeout_sec:
            self._halt_everything()
            self._publish_state(STATE_STALLED, f"map stale for {age:.2f}s")
            return

        # OK: allow exploration
        if self._current_state != STATE_OK:
            msg = String()
            msg.data = STATE_OK
            self.system_state_pub.publish(msg)
            self._current_state = STATE_OK
        en = Bool()
        en.data = True
        self.exploration_enable_pub.publish(en)

    def destroy_node(self):
        try:
            self._csv.close()
        finally:
            super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapHealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

