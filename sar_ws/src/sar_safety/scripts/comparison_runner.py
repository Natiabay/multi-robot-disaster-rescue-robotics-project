#!/usr/bin/env python3
"""
Comparison runner: waits for /mission_state COMPLETE for Alg1, writes summary stub,
then expects external relaunch for Alg2.

This node is used by comparison_run.launch.py which runs two full launches sequentially
at the process level (see sar_safety/launch/comparison_run.launch.py).
"""

from __future__ import annotations

import csv
import os
from datetime import datetime
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ComparisonRunner(Node):
    def __init__(self) -> None:
        super().__init__("comparison_runner")
        self.declare_parameter("output_dir", "results")
        self.declare_parameter("algorithm", "frontier")

        self.out_dir = self.get_parameter("output_dir").get_parameter_value().string_value
        self.algorithm = self.get_parameter("algorithm").get_parameter_value().string_value
        os.makedirs(self.out_dir, exist_ok=True)

        self.mission_state: str = "RUNNING"
        self.sub = self.create_subscription(String, "/mission_state", self._cb, 10)
        self.timer = self.create_timer(0.5, self._tick)
        self.start = self.get_clock().now().nanoseconds * 1e-9
        self.done_at: Optional[float] = None

    def _cb(self, msg: String) -> None:
        self.mission_state = msg.data
        if msg.data == "COMPLETE" and self.done_at is None:
            self.done_at = self.get_clock().now().nanoseconds * 1e-9

    def _tick(self) -> None:
        if self.done_at is None:
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self.out_dir, f"comparison_summary_{ts}.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp", "algorithm", "mission_complete_time_sec"])
            w.writerow([ts, self.algorithm, f"{(self.done_at - self.start):.2f}"])
        self.get_logger().info(f"Wrote comparison summary: {path}")
        rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ComparisonRunner()
    rclpy.spin(node)


if __name__ == "__main__":
    main()

