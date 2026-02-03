#!/usr/bin/env python3
"""
Algorithm 2: Next-Best-View (NBV) Exploration using Random Sampling.

- Candidate viewpoint sampling in free space (grid + random).
- Information gain estimation from occupancy grid entropy (unknown = 1, known = 0).
- Revisit penalty to reduce redundant exploration.
- Independent goal generation per robot (shared map optional).
- Termination: no candidates with positive score, or exploration complete.
"""

import math
import random
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener


FREE = 0
UNKNOWN = -1
OCCUPIED_THRESH = 50


class CoverageExplorer(Node):
    def __init__(self):
        super().__init__("nbv_explorer")

        self.declare_parameter("robot_namespace", "")
        self.declare_parameter("goal_tolerance", 0.5)
        self.declare_parameter("sampling_resolution", 2.0)
        self.declare_parameter("min_goal_distance", 1.0)
        self.declare_parameter("use_shared_map", True)
        self.declare_parameter("entropy_weight", 1.0)
        self.declare_parameter("revisit_penalty", 2.0)
        self.declare_parameter("distance_weight", 0.5)
        self.declare_parameter("fov_radius_cells", 8)
        self.declare_parameter("min_score_threshold", 0.1)
        self.declare_parameter("num_random_samples", 25)
        self.declare_parameter("map_stale_timeout_sec", 8.0)

        self.robot_namespace = self.get_parameter("robot_namespace").get_parameter_value().string_value
        self.goal_tolerance = self.get_parameter("goal_tolerance").get_parameter_value().double_value
        self.sampling_resolution = self.get_parameter("sampling_resolution").get_parameter_value().double_value
        self.min_goal_distance = self.get_parameter("min_goal_distance").get_parameter_value().double_value
        self.use_shared_map = self.get_parameter("use_shared_map").get_parameter_value().bool_value
        self.entropy_weight = self.get_parameter("entropy_weight").get_parameter_value().double_value
        self.revisit_penalty = self.get_parameter("revisit_penalty").get_parameter_value().double_value
        self.distance_weight = self.get_parameter("distance_weight").get_parameter_value().double_value
        self.fov_radius_cells = self.get_parameter("fov_radius_cells").get_parameter_value().integer_value
        self.min_score_threshold = self.get_parameter("min_score_threshold").get_parameter_value().double_value
        self.num_random_samples = self.get_parameter("num_random_samples").get_parameter_value().integer_value
        self.map_stale_timeout_sec = self.get_parameter("map_stale_timeout_sec").get_parameter_value().double_value

        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        self.ns = ns.strip("/") or "robot0"

        self.map_sub_shared = self.create_subscription(
            OccupancyGrid, "/shared_map", self._map_shared_cb, 10
        )
        self.map_sub_local = self.create_subscription(
            OccupancyGrid, f"{ns}/map", self._map_local_cb, 10
        )

        self.goal_pub = self.create_publisher(PoseStamped, f"{ns}/goal_pose", 10)
        self.candidate_marker_pub = self.create_publisher(
            MarkerArray, f"{ns}/nbv_candidates", 10
        )
        self.status_pub = self.create_publisher(String, f"{ns}/exploration_status", 10)
        self.exploration_enabled = True
        self.expl_enabled_sub = self.create_subscription(
            Bool, f"{ns}/exploration_enabled", self._expl_enabled_cb, 10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._map_data: Optional[np.ndarray] = None
        self._map_resolution = 0.05
        self._map_origin_x = 0.0
        self._map_origin_y = 0.0
        self._map_width = 0
        self._map_height = 0
        self._map_frame_id = ""
        self._last_map_hash = None
        self._last_map_change_time = self.get_clock().now().nanoseconds * 1e-9
        self._visited_cells: set = set()
        self._current_goal: Optional[Tuple[float, float]] = None
        self._goal_reached = False

        self.explore_timer = self.create_timer(2.0, self._explore_loop)
        self.get_logger().info(
            f"NBV Explorer (Alg2) ns={ns} entropy_weight={self.entropy_weight} revisit_penalty={self.revisit_penalty}"
        )

    def _map_shared_cb(self, msg: OccupancyGrid) -> None:
        if not self.use_shared_map:
            return
        self._update_map(msg)

    def _map_local_cb(self, msg: OccupancyGrid) -> None:
        if self.use_shared_map and self._map_data is not None:
            return
        self._update_map(msg)

    def _update_map(self, msg: OccupancyGrid) -> None:
        arr = np.array(msg.data, dtype=np.int32).reshape((msg.info.height, msg.info.width))
        h = hash(arr.tobytes())
        if h == self._last_map_hash:
            return
        self._last_map_hash = h
        self._last_map_change_time = self.get_clock().now().nanoseconds * 1e-9
        self._map_data = arr
        self._map_resolution = msg.info.resolution
        self._map_origin_x = msg.info.origin.position.x
        self._map_origin_y = msg.info.origin.position.y
        self._map_width = msg.info.width
        self._map_height = msg.info.height
        self._map_frame_id = msg.header.frame_id

    def _expl_enabled_cb(self, msg: Bool) -> None:
        self.exploration_enabled = bool(msg.data)

    def _publish_status(self, status: str) -> None:
        m = String()
        m.data = status
        self.status_pub.publish(m)

    def _world_to_map(self, wx: float, wy: float) -> Tuple[int, int]:
        mx = int((wx - self._map_origin_x) / self._map_resolution)
        my = int((wy - self._map_origin_y) / self._map_resolution)
        return mx, my

    def _map_to_world(self, mx: int, my: int) -> Tuple[float, float]:
        wx = mx * self._map_resolution + self._map_origin_x
        wy = my * self._map_resolution + self._map_origin_y
        return wx, wy

    def _valid(self, mx: int, my: int) -> bool:
        return 0 <= mx < self._map_width and 0 <= my < self._map_height

    def _is_free(self, mx: int, my: int) -> bool:
        return self._valid(mx, my) and int(self._map_data[my, mx]) == FREE

    def _is_unknown(self, mx: int, my: int) -> bool:
        return self._valid(mx, my) and int(self._map_data[my, mx]) == UNKNOWN

    def _is_occupied(self, mx: int, my: int) -> bool:
        return not self._valid(mx, my) or int(self._map_data[my, mx]) > OCCUPIED_THRESH

    def _information_gain_entropy(self, mx: int, my: int) -> float:
        """
        Information gain from occupancy grid entropy.
        Entropy per cell: 1 if unknown, 0 if known. Sum over FOV window.
        """
        r = self.fov_radius_cells
        total = 0.0
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                nx, ny = mx + dx, my + dy
                if not self._valid(nx, ny):
                    continue
                if dx * dx + dy * dy > r * r:
                    continue
                if self._is_unknown(nx, ny):
                    total += 1.0
        return total

    def _revisit_penalty_term(self, mx: int, my: int) -> float:
        """Penalty for revisiting: high if cell or nearby was visited."""
        if (mx, my) in self._visited_cells:
            return self.revisit_penalty
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                if (mx + dx, my + dy) in self._visited_cells:
                    return self.revisit_penalty * 0.5
        return 0.0

    def _is_near_obstacle(self, mx: int, my: int, radius: int = 5) -> bool:
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                if self._is_occupied(mx + dx, my + dy):
                    return True
        return False

    def _generate_candidates(self) -> List[Tuple[float, float, int, int]]:
        """List of (wx, wy, mx, my) in free space."""
        if self._map_data is None:
            return []
        step = max(1, int(self.sampling_resolution / self._map_resolution))
        candidates = []
        for y in range(0, self._map_height, step):
            for x in range(0, self._map_width, step):
                if not self._is_free(x, y) and not self._is_unknown(x, y):
                    continue
                if self._is_near_obstacle(x, y):
                    continue
                wx, wy = self._map_to_world(x, y)
                candidates.append((wx, wy, x, y))
        for _ in range(self.num_random_samples):
            x = random.randint(0, self._map_width - 1)
            y = random.randint(0, self._map_height - 1)
            if (self._is_free(x, y) or self._is_unknown(x, y)) and not self._is_near_obstacle(x, y):
                wx, wy = self._map_to_world(x, y)
                candidates.append((wx, wy, x, y))
        return candidates

    def _get_robot_pose(self) -> Optional[Tuple[float, float]]:
        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        try:
            t = self.tf_buffer.lookup_transform(
                self._map_frame_id or f"{ns}/map",
                f"{ns}/base_link",
                rclpy.time.Time(),
            )
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return None

    def _goal_pose_in_robot_map(self, wx: float, wy: float) -> Tuple[str, float, float]:
        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        robot_map_frame = f"{ns}/map" if ns else "map"
        if not self._map_frame_id or self._map_frame_id == robot_map_frame:
            return (self._map_frame_id or robot_map_frame, wx, wy)
        try:
            from tf2_geometry_msgs import do_transform_pose
            src = PoseStamped()
            src.header.frame_id = self._map_frame_id
            src.header.stamp = self.get_clock().now().to_msg()
            src.pose.position.x = wx
            src.pose.position.y = wy
            src.pose.position.z = 0.0
            src.pose.orientation.w = 1.0
            t = self.tf_buffer.lookup_transform(
                robot_map_frame, self._map_frame_id, rclpy.time.Time()
            )
            out = do_transform_pose(src, t)
            return (robot_map_frame, out.pose.position.x, out.pose.position.y)
        except Exception:
            return (self._map_frame_id, wx, wy)

    def _select_best_candidate(
        self,
        candidates: List[Tuple[float, float, int, int]],
    ) -> Optional[Tuple[float, float, int, int]]:
        rx, ry = self._get_robot_pose()
        if rx is None or ry is None:
            return None
        best = None
        best_score = -float("inf")
        for (wx, wy, mx, my) in candidates:
            dist = math.sqrt((wx - rx) ** 2 + (wy - ry) ** 2)
            if dist < self.min_goal_distance:
                continue
            ig = self._information_gain_entropy(mx, my)
            revisit = self._revisit_penalty_term(mx, my)
            dist_norm = 1.0 / (1.0 + dist)
            score = (
                self.entropy_weight * ig
                - revisit
                + self.distance_weight * dist_norm
            )
            if score > best_score and score >= self.min_score_threshold:
                best_score = score
                best = (wx, wy, mx, my)
        return best

    def _publish_candidate_markers(
        self,
        candidates: List[Tuple[float, float, int, int]],
    ) -> None:
        m = Marker()
        m.header.frame_id = self._map_frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "nbv_candidates"
        m.id = 0
        m.type = Marker.POINTS
        m.action = Marker.ADD
        m.scale.x = m.scale.y = 0.12
        m.color.r = 1.0
        m.color.g = 0.0
        m.color.b = 1.0
        m.color.a = 0.7
        for (wx, wy, _, _) in candidates[:50]:
            p = Point()
            p.x = wx
            p.y = wy
            p.z = 0.1
            m.points.append(p)
        ma = MarkerArray()
        ma.markers.append(m)
        self.candidate_marker_pub.publish(ma)

    def _publish_goal(self, wx: float, wy: float) -> None:
        frame, gx, gy = self._goal_pose_in_robot_map(wx, wy)
        goal = PoseStamped()
        goal.header.frame_id = frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)
        self._current_goal = (wx, wy)
        self._goal_reached = False
        mx, my = self._world_to_map(wx, wy)
        for dx in range(-4, 5):
            for dy in range(-4, 5):
                self._visited_cells.add((mx + dx, my + dy))
        self.get_logger().info(f"NBV goal published ({gx:.2f}, {gy:.2f})")

    def _explore_loop(self) -> None:
        if self._map_data is None:
            return
        if not self.exploration_enabled:
            self._publish_status("DISABLED")
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if (now - self._last_map_change_time) > self.map_stale_timeout_sec:
            self._publish_status("MAP_STALE")
            return
        rx, ry = self._get_robot_pose()
        if rx is None:
            return

        if self._current_goal:
            dist = math.sqrt(
                (rx - self._current_goal[0]) ** 2 + (ry - self._current_goal[1]) ** 2
            )
            if dist < self.goal_tolerance:
                self._goal_reached = True
                mx, my = self._world_to_map(self._current_goal[0], self._current_goal[1])
                for dx in range(-5, 6):
                    for dy in range(-5, 6):
                        self._visited_cells.add((mx + dx, my + dy))
                self._current_goal = None

        if self._current_goal is not None:
            return

        candidates = self._generate_candidates()
        self._publish_candidate_markers(candidates)

        if not candidates:
            self._publish_status("NO_CANDIDATES")
            return

        best = self._select_best_candidate(candidates)
        if best:
            self._publish_status("ACTIVE")
            wx, wy, _, _ = best
            self._publish_goal(wx, wy)
        else:
            self._publish_status("NO_UTILITY")


def main(args=None):
    rclpy.init(args=args)
    node = CoverageExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
