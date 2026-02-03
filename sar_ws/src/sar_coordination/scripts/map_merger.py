#!/usr/bin/env python3
"""
Map merger for two-robot SAR (ROS 2 Humble).

Purpose
-------
Publish a shared occupancy grid by fusing:
  - /robot1/map (frame: robot1_map)
  - /robot2/map (frame: robot2_map)

Assumptions (explicit and enforced in code)
-------------------------------------------
1) Both input maps have the same resolution (within a small tolerance).
2) A TF transform exists from output_frame (default: robot1_map) to the
   second map frame (default: robot2_map). In our system this is provided
   by a static transform publisher reflecting the known initial spawn offset.
3) The transform is approximately planar; yaw is permitted but for best results
   the map-frame yaw offset should be near zero (typical for identical spawn yaw).

Fusion rule
-----------
For each output cell:
  - If one source is known and the other is unknown, use the known value.
  - If both are known, take max(occ1, occ2) to preserve obstacles.
  - If both unknown, output unknown (-1).

This shared map is used by exploration (algorithm comparison) and evaluation.
Nav2 per-robot can still use each robot’s local SLAM map if desired.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener


UNKNOWN = -1


class MapMerger(Node):
    def __init__(self) -> None:
        super().__init__("map_merger")

        self.declare_parameter("robot1_map_topic", "/robot1/map")
        self.declare_parameter("robot2_map_topic", "/robot2/map")
        self.declare_parameter("output_topic", "/shared_map")
        self.declare_parameter("output_frame", "robot1_map")
        self.declare_parameter("publish_rate_hz", 1.0)
        self.declare_parameter("resolution_tolerance", 1e-6)

        self.robot1_map_topic = self.get_parameter("robot1_map_topic").get_parameter_value().string_value
        self.robot2_map_topic = self.get_parameter("robot2_map_topic").get_parameter_value().string_value
        self.output_topic = self.get_parameter("output_topic").get_parameter_value().string_value
        self.output_frame = self.get_parameter("output_frame").get_parameter_value().string_value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").get_parameter_value().double_value)
        self.resolution_tol = float(self.get_parameter("resolution_tolerance").get_parameter_value().double_value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map1: Optional[OccupancyGrid] = None
        self.map2: Optional[OccupancyGrid] = None

        self.sub1 = self.create_subscription(OccupancyGrid, self.robot1_map_topic, self._map1_cb, 10)
        self.sub2 = self.create_subscription(OccupancyGrid, self.robot2_map_topic, self._map2_cb, 10)
        self.pub = self.create_publisher(OccupancyGrid, self.output_topic, 10)

        period = 1.0 / max(self.publish_rate_hz, 1e-3)
        self.timer = self.create_timer(period, self._tick)

        self.get_logger().info(
            f"MapMerger running. map1={self.robot1_map_topic}, map2={self.robot2_map_topic}, "
            f"out={self.output_topic} (frame={self.output_frame})"
        )

    def _map1_cb(self, msg: OccupancyGrid) -> None:
        self.map1 = msg

    def _map2_cb(self, msg: OccupancyGrid) -> None:
        self.map2 = msg

    @staticmethod
    def _grid_bounds_in_frame(map_msg: OccupancyGrid) -> Tuple[float, float, float, float]:
        """Axis-aligned bounds in the map's own frame (xmin, xmax, ymin, ymax)."""
        res = float(map_msg.info.resolution)
        ox = float(map_msg.info.origin.position.x)
        oy = float(map_msg.info.origin.position.y)
        w = int(map_msg.info.width)
        h = int(map_msg.info.height)
        xmin = ox
        ymin = oy
        xmax = ox + w * res
        ymax = oy + h * res
        return xmin, xmax, ymin, ymax

    @staticmethod
    def _transform_point_2d(x: float, y: float, tx: float, ty: float, yaw: float) -> Tuple[float, float]:
        c = math.cos(yaw)
        s = math.sin(yaw)
        xr = c * x - s * y + tx
        yr = s * x + c * y + ty
        return xr, yr

    @staticmethod
    def _yaw_from_quat(q) -> float:
        # geometry_msgs/Quaternion
        # yaw (z) from quaternion
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _lookup_map2_to_output(self, map2_frame: str) -> Optional[Tuple[float, float, float]]:
        """Return (tx, ty, yaw) for transform output_frame <- map2_frame."""
        try:
            tf = self.tf_buffer.lookup_transform(self.output_frame, map2_frame, rclpy.time.Time())
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            yaw = self._yaw_from_quat(tf.transform.rotation)
            return tx, ty, yaw
        except Exception as e:
            self.get_logger().warn(f"TF unavailable for {self.output_frame} <- {map2_frame}: {e}")
            return None

    def _tick(self) -> None:
        if self.map1 is None:
            return

        # If robot2 map is absent, passthrough robot1 as shared map.
        if self.map2 is None:
            out = self.map1
            out.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(out)
            return

        map1 = self.map1
        map2 = self.map2

        res1 = float(map1.info.resolution)
        res2 = float(map2.info.resolution)
        if abs(res1 - res2) > self.resolution_tol:
            self.get_logger().error(f"Map resolutions differ: res1={res1} res2={res2}. Cannot merge.")
            return
        res = res1

        tf_params = self._lookup_map2_to_output(map2.header.frame_id)
        if tf_params is None:
            return
        tx, ty, yaw = tf_params

        # Compute bounds of map1 in output frame (map1 is assumed already in output_frame or aligned).
        m1_xmin, m1_xmax, m1_ymin, m1_ymax = self._grid_bounds_in_frame(map1)

        # Compute bounds of map2 in output frame by transforming its four corners.
        m2_xmin, m2_xmax, m2_ymin, m2_ymax = self._grid_bounds_in_frame(map2)
        corners = [
            (m2_xmin, m2_ymin),
            (m2_xmin, m2_ymax),
            (m2_xmax, m2_ymin),
            (m2_xmax, m2_ymax),
        ]
        tc = [self._transform_point_2d(x, y, tx, ty, yaw) for (x, y) in corners]
        xs = [p[0] for p in tc]
        ys = [p[1] for p in tc]
        m2o_xmin, m2o_xmax = min(xs), max(xs)
        m2o_ymin, m2o_ymax = min(ys), max(ys)

        out_xmin = min(m1_xmin, m2o_xmin)
        out_ymin = min(m1_ymin, m2o_ymin)
        out_xmax = max(m1_xmax, m2o_xmax)
        out_ymax = max(m1_ymax, m2o_ymax)

        out_w = int(math.ceil((out_xmax - out_xmin) / res))
        out_h = int(math.ceil((out_ymax - out_ymin) / res))
        if out_w <= 0 or out_h <= 0:
            self.get_logger().error("Invalid merged map dimensions.")
            return

        # Initialize unknown
        out_grid = np.full((out_h, out_w), UNKNOWN, dtype=np.int16)

        def blit_map_into_out(src: OccupancyGrid, transform: Optional[Tuple[float, float, float]]) -> None:
            src_w = int(src.info.width)
            src_h = int(src.info.height)
            src_res = float(src.info.resolution)
            src_ox = float(src.info.origin.position.x)
            src_oy = float(src.info.origin.position.y)
            src_arr = np.array(src.data, dtype=np.int16).reshape((src_h, src_w))

            if transform is None:
                ttx, tty, tyaw = 0.0, 0.0, 0.0
            else:
                ttx, tty, tyaw = transform

            # Forward map each source cell center into output frame
            for sy in range(src_h):
                wy = src_oy + (sy + 0.5) * src_res
                for sx in range(src_w):
                    v = int(src_arr[sy, sx])
                    if v == UNKNOWN:
                        continue
                    wx = src_ox + (sx + 0.5) * src_res
                    ox, oy = self._transform_point_2d(wx, wy, ttx, tty, tyaw)
                    ox_i = int((ox - out_xmin) / res)
                    oy_i = int((oy - out_ymin) / res)
                    if 0 <= ox_i < out_w and 0 <= oy_i < out_h:
                        cur = int(out_grid[oy_i, ox_i])
                        if cur == UNKNOWN:
                            out_grid[oy_i, ox_i] = v
                        else:
                            out_grid[oy_i, ox_i] = max(cur, v)

        # Map1: assumed in output frame; no transform.
        blit_map_into_out(map1, None)
        # Map2: transform into output frame.
        blit_map_into_out(map2, (tx, ty, yaw))

        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.output_frame
        out.info.resolution = float(res)
        out.info.width = int(out_w)
        out.info.height = int(out_h)
        out.info.origin.position.x = float(out_xmin)
        out.info.origin.position.y = float(out_ymin)
        out.info.origin.position.z = 0.0
        out.info.origin.orientation.w = 1.0
        out.data = out_grid.reshape(-1).astype(np.int8).tolist()

        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

