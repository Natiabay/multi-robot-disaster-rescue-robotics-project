#!/usr/bin/env python3
"""
Create /results/comparison_summary.csv from the most recent metrics CSVs.
"""

from __future__ import annotations

import csv
import glob
import os
from typing import Dict, Tuple


def _latest_metrics(metrics_dir: str, algorithm: str) -> Dict[str, str]:
    # pick latest file per robot for algorithm
    pattern = os.path.join(metrics_dir, f"metrics_{algorithm}_robot*.csv")
    files = glob.glob(pattern)
    files.sort(key=lambda p: os.path.getmtime(p), reverse=True)
    out = {}
    for p in files:
        base = os.path.basename(p)
        # metrics_{alg}_{robot}_{timestamp}.csv
        parts = base.split("_")
        if len(parts) < 4:
            continue
        robot = parts[2]
        if robot not in out:
            out[robot] = p
    return out


def _extract_last_row(path: str) -> Dict[str, str]:
    with open(path, "r", newline="") as f:
        r = csv.reader(f)
        header = next(r)
        last = None
        for row in r:
            last = row
        if last is None:
            return {}
        return dict(zip(header, last))


def main() -> None:
    results_dir = "results"
    metrics_dir = "metrics"
    os.makedirs(results_dir, exist_ok=True)

    summary_path = os.path.join(results_dir, "comparison_summary.csv")
    with open(summary_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "algorithm",
            "robot",
            "coverage_percent",
            "path_length",
            "goals_sent",
            "goals_reached",
            "goals_failed",
            "goal_success_rate",
            "victims_detected",
            "time_first_victim_sec",
            "time_all_victims_sec",
            "near_collision_count",
            "collision_count",
            "metrics_file",
        ])

        for alg in ("frontier", "nbv"):
            latest = _latest_metrics(metrics_dir, alg)
            for robot, path in latest.items():
                d = _extract_last_row(path)
                w.writerow([
                    alg,
                    robot,
                    d.get("coverage_percent", ""),
                    d.get("path_length", ""),
                    d.get("goals_sent", ""),
                    d.get("goals_reached", ""),
                    d.get("goals_failed", ""),
                    d.get("goal_success_rate", ""),
                    d.get("victims_detected", ""),
                    d.get("time_first_victim_sec", ""),
                    d.get("time_all_victims_sec", ""),
                    d.get("near_collision_count", ""),
                    d.get("collision_count", ""),
                    path,
                ])


if __name__ == "__main__":
    main()

