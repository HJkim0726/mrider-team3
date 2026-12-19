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
Detect one ArUco marker (default DICT_4X4_50, id 1) and estimate its pose.

Subscribes
  image_topic        sensor_msgs/Image       (default: RealSense colour stream)
  camera_info_topic  sensor_msgs/CameraInfo  intrinsics for the pose

Publishes
  /aruco/detected     std_msgs/Bool              every frame
  /aruco/pose         geometry_msgs/PoseStamped  marker in the camera optical
                                                 frame (x right, y down, z forward)
  /aruco/yaw          std_msgs/Float32           yaw of that pose, radians (ZYX,
                                                 same value as the overlay's yaw)
  /aruco/debug_image  sensor_msgs/Image          outlines + axes (optional)
  TF  <camera optical frame> -> aruco_marker_<id>  (optional)

The pose is only as right as marker_length: set it to the measured edge of the
black square. Without camera_info the node still reports detection, no pose.
"""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster


def rotation_matrix_to_quaternion(r):
    """Return (x, y, z, w) for a 3x3 rotation matrix."""
    trace = r[0, 0] + r[1, 1] + r[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
                (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    if r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        return (0.25 * s, (r[0, 1] + r[1, 0]) / s,
                (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s)
    if r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        return ((r[0, 1] + r[1, 0]) / s, 0.25 * s,
                (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s)
    s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
    return ((r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s,
            0.25 * s, (r[1, 0] - r[0, 1]) / s)


def rotation_matrix_to_rpy(r):
    """Return (roll, pitch, yaw) in radians, ZYX convention as tf2 uses."""
    roll = math.atan2(r[2, 1], r[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    yaw = math.atan2(r[1, 0], r[0, 0])
    return roll, pitch, yaw


def draw_text_block(img, lines, color):
    """Draw lines right-aligned in the top-right corner on a dark box."""
    font, scale, thick, pad, gap = cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1, 8, 6
    sizes = [cv2.getTextSize(s, font, scale, thick)[0] for s in lines]
    width = max(w for w, _ in sizes)
    line_h = max(h for _, h in sizes) + gap
    x0 = img.shape[1] - width - 2 * pad
    y1 = len(lines) * line_h + 2 * pad - gap
    overlay = img.copy()
    cv2.rectangle(overlay, (x0, 0), (img.shape[1], y1), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.6, img, 0.4, 0.0, dst=img)
    for i, (s, (w, h)) in enumerate(zip(lines, sizes)):
        y = pad + h + i * line_h
        cv2.putText(img, s, (img.shape[1] - pad - w, y), font, scale, color,
                    thick, cv2.LINE_AA)


class ArucoDetector(Node):

    def __init__(self):
        super().__init__("aruco_detector")
        image_topic = self.declare_parameter(
            "image_topic", "/camera/camera/color/image_raw").value
        info_topic = self.declare_parameter(
            "camera_info_topic", "/camera/camera/color/camera_info").value
        dict_name = self.declare_parameter("dictionary", "DICT_4X4_50").value
        self.target_id = self.declare_parameter("target_id", 1).value
        self.marker_length = self.declare_parameter("marker_length", 0.10).value
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        self.publish_debug = self.declare_parameter(
            "publish_debug_image", True).value

        if not hasattr(cv2.aruco, dict_name):
            raise ValueError(f"unknown ArUco dictionary '{dict_name}'")
        dict_id = getattr(cv2.aruco, dict_name)

        # OpenCV >= 4.7 moved detection into ArucoDetector; Ubuntu 22.04 ships 4.5.
        if hasattr(cv2.aruco, "ArucoDetector"):
            dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
            detector = cv2.aruco.ArucoDetector(
                dictionary, cv2.aruco.DetectorParameters())
            self._detect = detector.detectMarkers
        else:
            dictionary = cv2.aruco.Dictionary_get(dict_id)
            params = cv2.aruco.DetectorParameters_create()
            self._detect = lambda img: cv2.aruco.detectMarkers(
                img, dictionary, parameters=params)

        # Corner order matches detectMarkers (TL, TR, BR, BL), as SOLVEPNP_IPPE_SQUARE needs.
        h = self.marker_length / 2.0
        self.object_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
            dtype=np.float64)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None
        self.was_detected = None

        self.detected_pub = self.create_publisher(Bool, "/aruco/detected", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/aruco/pose", 10)
        self.yaw_pub = self.create_publisher(Float32, "/aruco/yaw", 10)
        self.debug_pub = (self.create_publisher(Image, "/aruco/debug_image", 1)
                          if self.publish_debug else None)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(
            CameraInfo, info_topic, self.on_camera_info, qos_profile_sensor_data)
        # Reliable, keep only the newest frame. Best effort lost most 1280x720 frames
        # (2.7 MB each): 9.8 of 30 per second arrived, with gaps up to 0.47 s, while
        # reliable depth 1 got 29.9 with none (measured 2026-12-19). The steering loop
        # (mitt_control marker_steering) stops at 0.3 s without a marker pose. Needs a
        # reliable publisher, which the RealSense driver is by default.
        image_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, image_topic, self.on_image, image_qos)

        self.get_logger().info(
            f"looking for {dict_name} id {self.target_id} "
            f"({self.marker_length * 100:.1f} cm) on {image_topic}")

    def on_camera_info(self, msg):
        if self.camera_matrix is None:
            self.get_logger().info(f"camera intrinsics received ({msg.width}x{msg.height})")
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)

    def on_image(self, msg):
        if not self.context.ok():  # Ctrl-C arrived mid-spin: publishers are gone
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detect(gray)

        target = None
        if ids is not None:
            for c, marker_id in zip(corners, ids.flatten()):
                if marker_id == self.target_id:
                    target = c.reshape(4, 2).astype(np.float64)
                    break

        detected = target is not None
        self.detected_pub.publish(Bool(data=detected))
        if detected != self.was_detected:
            self.get_logger().info(
                f"marker {self.target_id} {'FOUND' if detected else 'lost'}")
            self.was_detected = detected

        rvec = tvec = None
        if detected and self.camera_matrix is not None:
            ok, rvec, tvec = cv2.solvePnP(
                self.object_points, target, self.camera_matrix,
                self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                self.publish_pose(msg.header, rvec, tvec)
            else:
                rvec = tvec = None
        elif detected:
            self.get_logger().warn(
                "marker seen but no camera_info yet: pose skipped",
                throttle_duration_sec=5.0)

        if self.debug_pub is not None:
            self.publish_debug_image(frame, msg.header, corners, ids, rvec, tvec)

    def publish_pose(self, header, rvec, tvec):
        rot, _ = cv2.Rodrigues(rvec)
        qx, qy, qz, qw = rotation_matrix_to_quaternion(rot)
        x, y, z = (float(v) for v in tvec.flatten())

        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        self.pose_pub.publish(pose)
        self.yaw_pub.publish(Float32(data=float(rotation_matrix_to_rpy(rot)[2])))

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header = header
            t.child_frame_id = f"aruco_marker_{self.target_id}"
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = z
            t.transform.rotation = o
            self.tf_broadcaster.sendTransform(t)

        self.get_logger().info(
            f"marker {self.target_id}: dist {math.sqrt(x*x + y*y + z*z):.3f} m "
            f"(x {x:+.3f}, y {y:+.3f}, z {z:+.3f})",
            throttle_duration_sec=1.0)

    def publish_debug_image(self, frame, header, corners, ids, rvec, tvec):
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        if rvec is not None:
            cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs,
                              rvec, tvec, self.marker_length * 0.5)
            x, y, z = (float(v) for v in tvec.flatten())
            roll, pitch, yaw = (math.degrees(a) for a in
                                rotation_matrix_to_rpy(cv2.Rodrigues(rvec)[0]))
            draw_text_block(frame, [
                f"ArUco id {self.target_id}",
                f"x {x:+.3f} m",
                f"y {y:+.3f} m",
                f"z {z:+.3f} m",
                f"roll  {roll:+7.1f} deg",
                f"pitch {pitch:+7.1f} deg",
                f"yaw   {yaw:+7.1f} deg",
            ], (0, 255, 0))
        else:
            draw_text_block(frame, [f"ArUco id {self.target_id}: not detected"],
                            (0, 0, 255))
        out = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out.header = header
        self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # a callback raced the shutdown; only re-raise if still running
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
