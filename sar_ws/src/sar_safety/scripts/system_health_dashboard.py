#!/usr/bin/env python3
"""
Publish a single /sar_system_health topic containing system status.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from gazebo_msgs.msg import ContactsState
from sar_msgs.msg import SARSystemHealth


class SystemHealthDashboard(Node):
    def __init__(self) -> None:
        super().__init__("system_health_dashboard")

        self.declare_parameter("robot_namespaces", ["robot1", "robot2"])
        self.declare_parameter("coverage_topic", "/shared_map")
        self.declare_parameter("image_timeout_sec", 1.0)
        self.declare_parameter("map_timeout_sec", 2.0)

        self.robots = list(self.get_parameter("robot_namespaces").get_parameter_value().string_array_value)
        self.coverage_topic = self.get_parameter("coverage_topic").get_parameter_value().string_value
        self.image_timeout = self.get_parameter("image_timeout_sec").get_parameter_value().double_value
        self.map_timeout = self.get_parameter("map_timeout_sec").get_parameter_value().double_value

        self.system_state = "OK"
        self.mission_state = "RUNNING"
        self.map_last: Optional[float] = None
        self.coverage_percent: float = 0.0

        self.robot_image_last = {r: None for r in self.robots}
        self.robot_collision = {r: False for r in self.robots}
        self.robot_collision_count = {r: 0 for r in self.robots}
        self.robot_exploration_enabled = {r: True for r in self.robots}

        self.system_state_sub = self.create_subscription(String, "/system_state", self._system_state_cb, 10)
        self.mission_state_sub = self.create_subscription(String, "/mission_state", self._mission_state_cb, 10)
        self.map_sub = self.create_subscription(OccupancyGrid, self.coverage_topic, self._map_cb, 10)

        for r in self.robots:
            ns = f"/{r}"
            self.create_subscription(Image, f"{ns}/camera/image_raw", lambda m, rr=r: self._img_cb(rr, m), 10)
            self.create_subscription(ContactsState, f"{ns}/contacts", lambda m, rr=r: self._contact_cb(rr, m), 10)
            self.create_subscription(Bool, f"{ns}/exploration_enabled", lambda m, rr=r: self._expl_cb(rr, m), 10)

        self.pub = self.create_publisher(SARSystemHealth, "/sar_system_health", 10)
        self.timer = self.create_timer(0.5, self._tick)

    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds * 1e-9)

    def _system_state_cb(self, msg: String) -> None:
        self.system_state = msg.data

    def _mission_state_cb(self, msg: String) -> None:
        self.mission_state = msg.data

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.map_last = self._now()
        data = msg.data
        known = sum(1 for v in data if v != -1)
        total = len(data) if data else 1
        self.coverage_percent = float(known) / float(total) * 100.0

    def _img_cb(self, robot: str, msg: Image) -> None:
        self.robot_image_last[robot] = self._now()

    def _contact_cb(self, robot: str, msg: ContactsState) -> None:
        if msg.states:
            if not self.robot_collision[robot]:
                self.robot_collision_count[robot] += 1
            self.robot_collision[robot] = True

    def _expl_cb(self, robot: str, msg: Bool) -> None:
        self.robot_exploration_enabled[robot] = bool(msg.data)

    def _tick(self) -> None:
        now = self._now()
        h = SARSystemHealth()
        h.stamp = self.get_clock().now().to_msg()
        h.system_state = self.system_state
        h.mission_state = self.mission_state
        h.coverage_percent = float(self.coverage_percent)

        map_age = (now - self.map_last) if self.map_last is not None else 1e9
        h.last_map_age_sec = float(map_age)
        h.map_stalled = map_age > self.map_timeout

        # Vision OK if all robot images fresh
        img_ages = []
        for r in self.robots:
            last = self.robot_image_last[r]
            age = (now - last) if last is not None else 1e9
            img_ages.append(age)
        h.last_image_age_sec = float(max(img_ages) if img_ages else 1e9)
        h.vision_ok = h.last_image_age_sec <= self.image_timeout

        # Collision aggregated
        h.collision = any(self.robot_collision.values())
        h.collision_count = int(sum(self.robot_collision_count.values()))
        h.exploration_enabled = all(self.robot_exploration_enabled.values())

        # slam/nav2 flags are derived from system_state
        h.slam_ok = h.system_state not in ("SLAM_FAILURE",)
        h.nav2_ok = h.system_state not in ("SYSTEM_ERROR", "SLAM_FAILURE", "COLLISION", "STALLED")

        self.pub.publish(h)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SystemHealthDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

