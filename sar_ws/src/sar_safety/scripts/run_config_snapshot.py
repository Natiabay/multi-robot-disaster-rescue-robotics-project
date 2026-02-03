#!/usr/bin/env python3
"""
Parameter snapshot at launch to prevent drift.
Writes a run_config.yaml containing launch args + parameter file contents.
"""

from __future__ import annotations

import os
from datetime import datetime

import rclpy
from rclpy.node import Node


class RunConfigSnapshot(Node):
    def __init__(self) -> None:
        super().__init__("run_config_snapshot")
        self.declare_parameter("output_dir", "results")
        self.declare_parameter("algorithm", "frontier")
        self.declare_parameter("nav2_robot1_yaml", "")
        self.declare_parameter("nav2_robot2_yaml", "")
        self.declare_parameter("slam_robot1_yaml", "")
        self.declare_parameter("slam_robot2_yaml", "")

        out_dir = self.get_parameter("output_dir").get_parameter_value().string_value
        alg = self.get_parameter("algorithm").get_parameter_value().string_value
        n1 = self.get_parameter("nav2_robot1_yaml").get_parameter_value().string_value
        n2 = self.get_parameter("nav2_robot2_yaml").get_parameter_value().string_value
        s1 = self.get_parameter("slam_robot1_yaml").get_parameter_value().string_value
        s2 = self.get_parameter("slam_robot2_yaml").get_parameter_value().string_value

        os.makedirs(out_dir, exist_ok=True)
        # Requirement: fixed snapshot path to prevent drift.
        path = os.path.join(out_dir, "run_config.yaml")
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        with open(path, "w", encoding="utf-8") as f:
            f.write(f"timestamp: {ts}\n")
            f.write(f"algorithm: {alg}\n")
            f.write("files:\n")
            for label, p in [("nav2_robot1", n1), ("nav2_robot2", n2), ("slam_robot1", s1), ("slam_robot2", s2)]:
                f.write(f"  {label}: {p}\n")
            f.write("\n---\n")
            for label, p in [("nav2_robot1", n1), ("nav2_robot2", n2), ("slam_robot1", s1), ("slam_robot2", s2)]:
                if not p:
                    continue
                try:
                    with open(p, "r", encoding="utf-8") as pf:
                        f.write(f"# BEGIN {label}: {p}\n")
                        f.write(pf.read())
                        f.write(f"\n# END {label}\n\n")
                except Exception as e:
                    f.write(f"# ERROR reading {label} at {p}: {e}\n")

        self.get_logger().info(f"Wrote run config snapshot: {path}")
        # One-shot
        rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RunConfigSnapshot()
    rclpy.spin(node)


if __name__ == "__main__":
    main()

