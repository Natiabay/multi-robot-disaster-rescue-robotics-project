#!/usr/bin/env python3
"""
Reproducible algorithm comparison mode (process-level sequential runs).

This launch starts two separate ROS 2 launch processes sequentially to guarantee:
- identical world
- identical spawns
- identical victim placement
- identical params

It writes run_config snapshots and leaves metrics CSVs in ./results/.
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description() -> LaunchDescription:
    # Run Algorithm 1 headless, then Algorithm 2 headless.
    # NOTE: Uses bash so the process exits cleanly between runs.
    cmd = [
        "bash",
        "-lc",
        "set -euo pipefail; "
        "mkdir -p results; "
        "echo '[comparison] run Alg1 frontier'; "
        "ros2 launch sar_bringup sar_system.launch.py gui:=false rviz:=false algorithm:=frontier; "
        "echo '[comparison] run Alg2 nbv'; "
        "ros2 launch sar_bringup sar_system.launch.py gui:=false rviz:=false algorithm:=nbv; "
        "echo '[comparison] aggregate comparison_summary.csv'; "
        "python3 \"$(ros2 pkg prefix sar_safety)/lib/sar_safety/aggregate_comparison.py\"; ",
    ]

    return LaunchDescription(
        [
            ExecuteProcess(cmd=cmd, output="screen"),
        ]
    )

