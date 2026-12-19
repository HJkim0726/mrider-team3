#!/usr/bin/env python3
# Copyright 2026 Jaerock Kwon
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Republish /scan_raw as /scan with a usable range_min / range_max.

WHY THIS EXISTS (found 2026-12-02 on an A1M8, firmware 1.20, rplidar_ros 2.1.4)
------------------------------------------------------------------------------
rplidar_ros asks the LiDAR which scan modes it supports and takes the mode's
max distance as LaserScan.range_max. Firmware 1.20 answers that query with an
empty list, so the driver publishes range_max = 0.0. Consumers that drop
points beyond range_max (laser_geometry, hence the Nav2 costmaps) would then
see nothing at all, and say nothing about it.

The same empty answer is why real.launch.py runs the driver with
angle_compensate off: with it on, the driver sizes an array from a garbage
sample rate and aborts with std::bad_array_new_length.

The real fix is newer LiDAR firmware. This node only touches a message whose
limits are unusable (range_max <= range_min), so on a fixed LiDAR it is a
plain relay and can be removed at leisure. The defaults are the twin's
(mitt_sensors.xacro: 0.15 m .. 12.0 m), so real and simulated /scan agree.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Return planar yaw (rad) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def mask_footprint_ranges(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tx: float,
    ty: float,
    yaw: float,
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
):
    """Mask LaserScan beams whose hit point falls inside the footprint box (m, rad)."""
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    out = list(ranges)
    for i, r in enumerate(out):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        ang = angle_min + i * angle_increment
        lx = r * math.cos(ang)
        ly = r * math.sin(ang)
        bx = tx + cos_y * lx - sin_y * ly
        by = ty + sin_y * lx + cos_y * ly
        if min_x <= bx <= max_x and min_y <= by <= max_y:
            out[i] = float("nan")
    return out


class ScanRangeFix(Node):

    def __init__(self):
        super().__init__("scan_range_fix")
        self.range_min = self.declare_parameter("range_min", 0.15).value
        self.range_max = self.declare_parameter("range_max", 12.0).value
        self.footprint_mask = bool(
            self.declare_parameter("footprint_mask", False).value
        )
        self.footprint_frame = str(
            self.declare_parameter("footprint_frame", "base_link").value
        )
        self.fp_min_x = float(self.declare_parameter("footprint_min_x", -0.23).value)
        self.fp_max_x = float(self.declare_parameter("footprint_max_x", 0.76).value)
        self.fp_min_y = float(self.declare_parameter("footprint_min_y", -0.29).value)
        self.fp_max_y = float(self.declare_parameter("footprint_max_y", 0.29).value)
        self.warned = False
        self.tf_warned = False
        self._cached_tf = None
        self._tf_buffer = None
        self._tf_listener = None
        if self.footprint_mask:
            import tf2_ros

            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(
            LaserScan, "scan_raw", self.on_scan, qos_profile_sensor_data)

    def _lookup_2d_tf(self, scan_frame: str):
        if self._cached_tf is not None:
            return self._cached_tf
        if self._tf_buffer is None or not scan_frame:
            return None
        try:
            t = self._tf_buffer.lookup_transform(
                self.footprint_frame, scan_frame, rclpy.time.Time()
            )
        except Exception as exc:
            if not self.tf_warned:
                self.get_logger().warn(
                    f"waiting for static TF {self.footprint_frame} <- "
                    f"{scan_frame} before masking footprint ({exc})"
                )
                self.tf_warned = True
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        self._cached_tf = (tr.x, tr.y, quat_to_yaw(q.x, q.y, q.z, q.w))
        self.get_logger().info(
            f"footprint mask active in {self.footprint_frame}: "
            f"x=[{self.fp_min_x:.2f}, {self.fp_max_x:.2f}], "
            f"y=[{self.fp_min_y:.2f}, {self.fp_max_y:.2f}] m "
            f"(TF {self.footprint_frame}<-{scan_frame} "
            f"xy=({tr.x:+.3f},{tr.y:+.3f}), "
            f"yaw={math.degrees(self._cached_tf[2]):+.1f} deg)"
        )
        return self._cached_tf

    def on_scan(self, msg):
        if not msg.range_max > msg.range_min:
            if not self.warned:
                self.get_logger().warn(
                    f"driver reports range_min={msg.range_min} "
                    f"range_max={msg.range_max}; publishing "
                    f"{self.range_min}..{self.range_max} instead. LiDAR "
                    "firmware too old for the driver's scan-mode query?")
                self.warned = True
            msg.range_min = self.range_min
            msg.range_max = self.range_max
        if self.footprint_mask:
            tf_2d = self._lookup_2d_tf(msg.header.frame_id)
            if tf_2d is not None:
                tx, ty, yaw = tf_2d
                msg.ranges = mask_footprint_ranges(
                    msg.ranges,
                    msg.angle_min,
                    msg.angle_increment,
                    msg.range_min,
                    msg.range_max,
                    tx,
                    ty,
                    yaw,
                    self.fp_min_x,
                    self.fp_max_x,
                    self.fp_min_y,
                    self.fp_max_y,
                )
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanRangeFix()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
