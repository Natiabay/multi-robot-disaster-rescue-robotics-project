#!/usr/bin/env python3
"""
Mission termination guarantee.

Publishes /mission_state = COMPLETE if:
- coverage stops increasing for a timeout OR
- both robots report frontier/candidate exhaustion.

Also disables exploration when mission completes.
"""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from nav_msgs.msg import OccupancyGrid


class MissionCoordinator(Node):
    def __init__(self) -> None:
        super().__init__("mission_coordinator")

        self.declare_parameter("robot_namespaces", ["robot1", "robot2"])
        self.declare_parameter("map_topic", "/shared_map")
        self.declare_parameter("coverage_plateau_timeout_sec", 12.0)
        self.declare_parameter("coverage_epsilon_percent", 0.2)

        self.robots = list(self.get_parameter("robot_namespaces").get_parameter_value().string_array_value)
        self.map_topic = self.get_parameter("map_topic").get_parameter_value().string_value
        self.plateau_timeout = self.get_parameter("coverage_plateau_timeout_sec").get_parameter_value().double_value
        self.eps = self.get_parameter("coverage_epsilon_percent").get_parameter_value().double_value

        self.mission_state = "RUNNING"
        self.mission_pub = self.create_publisher(String, "/mission_state", 10)

        self.expl_pub = {}
        self.status = {r: "" for r in self.robots}
        for r in self.robots:
            ns = f"/{r}"
            self.expl_pub[r] = self.create_publisher(Bool, f"{ns}/exploration_enabled", 10)
            self.create_subscription(String, f"{ns}/exploration_status", lambda m, rr=r: self._status_cb(rr, m), 10)

        self.map_sub = self.create_subscription(OccupancyGrid, self.map_topic, self._map_cb, 10)

        self.last_cov: Optional[float] = None
        self.last_cov_change = time.time()
        self.timer = self.create_timer(0.5, self._tick)

    def _status_cb(self, robot: str, msg: String) -> None:
        self.status[robot] = msg.data

    def _map_cb(self, msg: OccupancyGrid) -> None:
        data = msg.data
        known = sum(1 for v in data if v != -1)
        total = len(data) if data else 1
        cov = float(known) / float(total) * 100.0
        if self.last_cov is None:
            self.last_cov = cov
            self.last_cov_change = time.time()
            return
        if (cov - self.last_cov) > self.eps:
            self.last_cov = cov
            self.last_cov_change = time.time()

    def _publish_mission(self, state: str) -> None:
        if self.mission_state == state:
            return
        self.mission_state = state
        m = String()
        m.data = state
        self.mission_pub.publish(m)

    def _disable_exploration(self) -> None:
        b = Bool()
        b.data = False
        for r in self.robots:
            self.expl_pub[r].publish(b)

    def _tick(self) -> None:
        if self.mission_state == "COMPLETE":
            return
        plateau = (time.time() - self.last_cov_change) > self.plateau_timeout
        exhausted = all(self.status[r] in ("NO_FRONTIERS", "NO_CANDIDATES", "NO_UTILITY") for r in self.robots)
        if plateau or exhausted:
            self._publish_mission("COMPLETE")
            self._disable_exploration()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

