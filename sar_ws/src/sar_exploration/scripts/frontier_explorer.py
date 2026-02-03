#!/usr/bin/env python3
"""
Algorithm 1: Wavefront Frontier Detection with Utility-Based Goal Assignment.

- Frontier detection from SLAM Toolbox occupancy grid (or shared map).
- Information gain scoring: explicit unknown cell count in frontier neighborhood.
- Cost penalty using Nav2 global path length (ComputePathToPose action).
- Decentralized goal selection: publish claimed goal; filter others' claims.
- Termination: no frontiers, or all filtered, or exploration complete.
"""

import math
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, String
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from nav2_msgs.action import ComputePathToPose


# Occupancy values
FREE = 0
UNKNOWN = -1
OCCUPIED_THRESH = 50


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("frontier_explorer")

        self.declare_parameter("robot_namespace", "")
        self.declare_parameter("goal_tolerance", 0.5)
        self.declare_parameter("frontier_size_threshold", 5)
        self.declare_parameter("min_frontier_distance", 1.0)
        self.declare_parameter("use_shared_map", True)
        self.declare_parameter("path_cost_weight", 0.5)  # alpha: cost = path_cost_weight * path_length
        self.declare_parameter("info_gain_weight", 1.0)
        self.declare_parameter("claim_radius", 1.5)  # filter frontiers within this of other's claim
        self.declare_parameter("path_timeout_sec", 2.0)
        self.declare_parameter("map_stale_timeout_sec", 8.0)

        self.robot_namespace = self.get_parameter("robot_namespace").get_parameter_value().string_value
        self.goal_tolerance = self.get_parameter("goal_tolerance").get_parameter_value().double_value
        self.frontier_size_threshold = self.get_parameter("frontier_size_threshold").get_parameter_value().integer_value
        self.min_frontier_distance = self.get_parameter("min_frontier_distance").get_parameter_value().double_value
        self.use_shared_map = self.get_parameter("use_shared_map").get_parameter_value().bool_value
        self.path_cost_weight = self.get_parameter("path_cost_weight").get_parameter_value().double_value
        self.info_gain_weight = self.get_parameter("info_gain_weight").get_parameter_value().double_value
        self.claim_radius = self.get_parameter("claim_radius").get_parameter_value().double_value
        self.path_timeout_sec = self.get_parameter("path_timeout_sec").get_parameter_value().double_value
        self.map_stale_timeout_sec = self.get_parameter("map_stale_timeout_sec").get_parameter_value().double_value

        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        self.ns = ns.strip("/") or "robot0"

        # Map: prefer shared_map when use_shared_map and available
        self.map_sub_shared = self.create_subscription(
            OccupancyGrid, "/shared_map", self._map_shared_cb, 10
        )
        self.map_sub_local = self.create_subscription(
            OccupancyGrid, f"{ns}/map", self._map_local_cb, 10
        )

        self.goal_pub = self.create_publisher(PoseStamped, f"{ns}/goal_pose", 10)
        self.claim_pub = self.create_publisher(PoseStamped, f"{ns}/claimed_goal", 10)
        self.frontier_marker_pub = self.create_publisher(MarkerArray, f"{ns}/frontiers", 10)
        self.status_pub = self.create_publisher(String, f"{ns}/exploration_status", 10)

        self.exploration_enabled = True
        self.expl_enabled_sub = self.create_subscription(
            Bool, f"{ns}/exploration_enabled", self._expl_enabled_cb, 10
        )

        # Other robot's claim (decentralized: avoid same goal)
        other = "robot2" if self.ns == "robot1" else "robot1"
        self.other_claim_sub = self.create_subscription(
            PoseStamped, f"/{other}/claimed_goal", self._other_claim_cb, 10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        action_name = f"{ns}/compute_path_to_pose" if ns else "/compute_path_to_pose"
        self.path_client = ActionClient(self, ComputePathToPose, action_name)

        # State
        self._map_data: Optional[np.ndarray] = None
        self._map_resolution = 0.05
        self._map_origin_x = 0.0
        self._map_origin_y = 0.0
        self._map_width = 0
        self._map_height = 0
        self._map_frame_id = ""
        self._last_map_hash = None
        self._last_map_change_time = self.get_clock().now().nanoseconds * 1e-9
        self._current_goal: Optional[Tuple[float, float]] = None
        self._goal_reached = False
        self._other_claimed: Optional[Tuple[float, float]] = None
        self._path_result_pending = False

        self.explore_timer = self.create_timer(2.0, self._explore_loop)
        self.get_logger().info(
            f"Frontier Explorer (Alg1) ns={ns} use_shared_map={self.use_shared_map}"
        )

    def _map_shared_cb(self, msg: OccupancyGrid) -> None:
        if not self.use_shared_map:
            return
        self._update_map(msg)

    def _map_local_cb(self, msg: OccupancyGrid) -> None:
        if self.use_shared_map and self._map_data is not None:
            return  # prefer shared once we have it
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

    def _other_claim_cb(self, msg: PoseStamped) -> None:
        self._other_claimed = (msg.pose.position.x, msg.pose.position.y)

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

    def _information_gain(self, frontier_cells: List[Tuple[int, int]]) -> float:
        """Information gain = number of unknown cells adjacent to frontier (explicit formula)."""
        count = 0
        neighbors = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        seen = set()
        for (mx, my) in frontier_cells:
            for dx, dy in neighbors:
                nx, ny = mx + dx, my + dy
                if (nx, ny) in seen:
                    continue
                if self._is_unknown(nx, ny):
                    count += 1
                    seen.add((nx, ny))
        return float(count)

    def _find_frontiers(self) -> List[Tuple[List[Tuple[int, int]], float, float, float]]:
        """Returns list of (frontier_cells, cx_world, cy_world, info_gain)."""
        if self._map_data is None:
            return []
        frontiers: List[Tuple[List[Tuple[int, int]], float, float, float]] = []
        visited = set()
        neighbors = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

        for y in range(self._map_height):
            for x in range(self._map_width):
                if (x, y) in visited or not self._is_free(x, y):
                    continue
                has_unknown = any(
                    self._is_unknown(x + dx, y + dy) for dx, dy in neighbors
                )
                if not has_unknown:
                    continue
                stack = [(x, y)]
                group = []
                while stack:
                    cx, cy = stack.pop()
                    if (cx, cy) in visited:
                        continue
                    if not self._is_free(cx, cy):
                        continue
                    visited.add((cx, cy))
                    group.append((cx, cy))
                    for dx, dy in neighbors:
                        nx, ny = cx + dx, cy + dy
                        if self._is_unknown(nx, ny) and (nx, ny) not in visited:
                            stack.append((nx, ny))
                if len(group) >= self.frontier_size_threshold:
                    cx = sum(p[0] for p in group) / len(group)
                    cy = sum(p[1] for p in group) / len(group)
                    wx, wy = self._map_to_world(int(cx), int(cy))
                    ig = self._information_gain(group)
                    frontiers.append((group, wx, wy, ig))
        return frontiers

    def _get_robot_pose(self) -> Optional[Tuple[float, float]]:
        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        try:
            t = self.tf_buffer.lookup_transform(
                self._map_frame_id or f"{ns}/map",
                f"{ns}/base_link",
                rclpy.time.Time(),
            )
            return (
                t.transform.translation.x,
                t.transform.translation.y,
            )
        except Exception:
            return None

    def _path_length_for_goal(self, wx: float, wy: float) -> Optional[float]:
        frame, gx, gy = self._goal_pose_in_robot_map(wx, wy)
        if not self.path_client.wait_for_server(timeout_sec=0.3):
            return None
        goal_msg = ComputePathToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0

        future = self.path_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.path_timeout_sec)
        if not future.done() or not future.result().accepted:
            return None
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.path_timeout_sec
        )
        if not result_future.done():
            return None
        res = result_future.result().result
        if res.path is None or len(res.path.poses) < 2:
            return None
        path = res.path.poses
        length = 0.0
        for i in range(1, len(path)):
            a, b = path[i - 1].pose.position, path[i].pose.position
            length += math.sqrt(
                (b.x - a.x) ** 2 + (b.y - a.y) ** 2
            )
        return length

    def _is_claimed_by_other(self, wx: float, wy: float) -> bool:
        if self._other_claimed is None:
            return False
        ox, oy = self._other_claimed
        return math.sqrt((wx - ox) ** 2 + (wy - oy) ** 2) < self.claim_radius

    def _publish_frontier_markers(
        self,
        frontiers: List[Tuple[List[Tuple[int, int]], float, float, float]],
    ) -> None:
        ma = MarkerArray()
        for i, (cells, _, _, _) in enumerate(frontiers):
            m = Marker()
            m.header.frame_id = self._map_frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "frontiers"
            m.id = i
            m.type = Marker.POINTS
            m.action = Marker.ADD
            m.scale.x = m.scale.y = 0.08
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.color.a = 1.0
            for mx, my in cells:
                wx, wy = self._map_to_world(mx, my)
                p = Point()
                p.x = wx
                p.y = wy
                p.z = 0.05
                m.points.append(p)
            ma.markers.append(m)
        self.frontier_marker_pub.publish(ma)

    def _goal_pose_in_robot_map(self, wx: float, wy: float) -> Tuple[str, float, float]:
        """Return (frame_id, x, y) for goal in robot's map frame (for Nav2)."""
        ns = f"/{self.robot_namespace}" if self.robot_namespace else ""
        robot_map_frame = f"{ns}/map" if ns else "map"
        if not self._map_frame_id or self._map_frame_id == robot_map_frame:
            return (self._map_frame_id or robot_map_frame, wx, wy)
        try:
            from tf2_geometry_msgs import do_transform_pose
            from geometry_msgs.msg import PoseStamped, Pose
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
        except Exception as e:
            self.get_logger().warn(f"TF for goal: {e}, using raw")
            return (self._map_frame_id, wx, wy)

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
        self._current_goal = (wx, wy)  # store in shared frame for distance check
        self._goal_reached = False
        claim = PoseStamped()
        claim.header.frame_id = self._map_frame_id or frame
        claim.pose.position.x = wx
        claim.pose.position.y = wy
        claim.pose.orientation.w = 1.0
        self.claim_pub.publish(claim)
        self.get_logger().info(f"Goal published ({gx:.2f}, {gy:.2f}) in {frame}")

    def _expl_enabled_cb(self, msg: Bool) -> None:
        self.exploration_enabled = bool(msg.data)

    def _publish_status(self, status: str) -> None:
        m = String()
        m.data = status
        self.status_pub.publish(m)

    def _explore_loop(self) -> None:
        if self._map_data is None:
            return
        if not self.exploration_enabled:
            self._publish_status("DISABLED")
            return

        # HARD autonomy: if map frozen, do not generate goals
        now = self.get_clock().now().nanoseconds * 1e-9
        if (now - self._last_map_change_time) > self.map_stale_timeout_sec:
            self._publish_status("MAP_STALE")
            return
        rx, ry = self._get_robot_pose()
        if rx is None:
            return

        # Check if current goal reached
        if self._current_goal:
            dist = math.sqrt(
                (rx - self._current_goal[0]) ** 2 + (ry - self._current_goal[1]) ** 2
            )
            if dist < self.goal_tolerance:
                self._goal_reached = True
                self._current_goal = None

        if self._current_goal is not None:
            return  # still going to current goal

        frontiers = self._find_frontiers()
        self._publish_frontier_markers(frontiers)

        if not frontiers:
            self._publish_status("NO_FRONTIERS")
            return

        # Filter: min distance, not claimed by other
        candidates = []
        for (cells, wx, wy, ig) in frontiers:
            dist = math.sqrt((wx - rx) ** 2 + (wy - ry) ** 2)
            if dist < self.min_frontier_distance:
                continue
            if self._is_claimed_by_other(wx, wy):
                continue
            candidates.append((cells, wx, wy, ig, dist))

        if not candidates:
            self._publish_status("NO_CANDIDATES")
            return

        # Sort by information gain descending (preliminary)
        candidates.sort(key=lambda x: -x[3])

        # Utility-based: score = info_gain - path_cost_weight * path_length
        best_score = -float("inf")
        best_wx, best_wy = None, None
        for (cells, wx, wy, ig, dist) in candidates[:5]:
            path_len = self._path_length_for_goal(wx, wy)
            if path_len is None:
                path_len = dist * 1.5  # fallback
            # Explicit formula: utility = info_gain_weight * IG - path_cost_weight * path_length
            score = self.info_gain_weight * ig - self.path_cost_weight * path_len
            if score > best_score:
                best_score = score
                best_wx, best_wy = wx, wy

        if best_wx is not None and best_score > 0:
            self._publish_status("ACTIVE")
            self._publish_goal(best_wx, best_wy)
        else:
            self._publish_status("NO_UTILITY")


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
