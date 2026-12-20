#!/usr/bin/env python3
"""
Steering loop on the laptop, for a Teensy flashed with steering.effortCommand (vehicle 3).

The road-wheel angle comes from an ArUco marker that turns with the wheels, seen by the
D455 (mitt_perception aruco_detector). This node runs the steering PID on it and sends the
Teensy only what goes to the motor driver. Drive speed passes through unchanged.

  mitt_hardware --/mitt/dbw/command------> this node --/mitt/dbw/effort_command--> Teensy
     (target angle rad, speed m/s)              (steering_angle field = effort -1..1)
  mitt_hardware <-/mitt/dbw/status-------- this node <-/mitt/dbw/teensy_status--- Teensy
     (steering_angle = marker angle)
                                  /aruco/pose --^

Subscribes
  /mitt/dbw/command        mitt_msgs/DbwCommand        target from mitt_hardware
  /aruco/pose              geometry_msgs/PoseStamped   marker in the camera optical frame
  /mitt/dbw/teensy_status  mitt_msgs/DbwStatus         the Teensy's own status
Publishes
  /mitt/dbw/effort_command mitt_msgs/DbwCommand        steering effort + speed, rate_hz
  /mitt/dbw/status         mitt_msgs/DbwStatus         Teensy status with the marker angle,
                                                       the target, and this node's faults
Service
  ~/set_center             std_srvs/Trigger            wheels straight: store that marker
                                                       pose as 0 rad (saved to center_file)

Measurement: the marker's orientation goes into base_link through the camera TF; the angle is
its rotation about base_link z since the stored straight-ahead pose, times ratio (1.0: the
marker turns with the road wheel).

The Teensy no longer judges steering. This node does:
  marker angle missing, stale or implausible -> effort 0, speed 0, FAULT_ENCODER
  no straight-ahead pose stored             -> effort 0, speed 0, FAULT_CALIBRATION
  effort without movement (a stop)          -> stop pushing that way, FAULT_STALL;
                                               speed is left alone
  target past max_angle                     -> clamped; |angle| >= max_angle sets FAULT_AT_LIMIT
If this node or mitt_hardware stops, the Teensy's own 500 ms command timeout stops the car.
"""

import collections
import math
import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from mitt_msgs.msg import DbwCommand, DbwStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from marker_steering_core import (
    Pid, StallGuard, clamp, mean_rotation, quaternion_to_matrix, steering_angle)


class MarkerSteering(Node):

    def __init__(self):
        super().__init__("marker_steering")
        p = self.declare_parameter
        self.base_frame = p("base_frame", "base_link").value
        # Empty: the pose's own frame (camera_color_optical_frame, needs the RealSense TF).
        # camera_optical_link uses only the URDF; it has the same axes.
        self.camera_frame = p("camera_frame", "").value
        self.ratio = p("ratio", 1.0).value
        self.center_file = os.path.expanduser(
            p("center_file", "~/.ros/mitt_marker_steering_center.yaml").value)
        self.max_angle = p("max_angle", 0.30).value
        self.valid_angle = p("valid_angle", 0.50).value
        self.measurement_timeout = p("measurement_timeout", 0.30).value
        self.target_timeout = p("target_timeout", 0.50).value
        rate_hz = p("rate_hz", 50.0).value
        self.pid = Pid(p("kp", 2.0).value, p("ki", 0.0).value, p("kd", 0.0).value,
                       p("deadband", 0.0175).value, self.max_angle)
        self.stall = StallGuard(p("stall_min_effort", 0.3).value,
                                p("stall_movement", 0.026).value,
                                p("stall_timeout", 1.5).value,
                                p("stall_hold", 1.0).value)
        self.add_on_set_parameters_callback(self.on_set_parameters)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_rotations = {}

        self.center = self.load_center()
        self.recent = collections.deque()       # (seconds, R base<-marker) for set_center
        self.measured = None                    # rad
        self.measured_s = None                  # image stamp, seconds
        self.rate = 0.0
        self.target = None                      # DbwCommand
        self.target_rx_s = None
        self.teensy_mode = None
        self.last_control_s = None

        self.command_pub = self.create_publisher(
            DbwCommand, "/mitt/dbw/effort_command", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(
            DbwStatus, "/mitt/dbw/status", qos_profile_sensor_data)
        self.create_subscription(
            DbwCommand, "/mitt/dbw/command", self.on_target, qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, "/aruco/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(
            DbwStatus, "/mitt/dbw/teensy_status", self.on_teensy_status,
            qos_profile_sensor_data)
        self.create_service(Trigger, "~/set_center", self.on_set_center)
        self.create_timer(1.0 / rate_hz, self.control)

        if self.center is None:
            self.get_logger().warn(
                f"no straight-ahead pose in {self.center_file}. Wheels straight, marker "
                "visible, then: ros2 service call /marker_steering/set_center "
                "std_srvs/srv/Trigger")
        self.get_logger().info(
            f"steering loop on the laptop: kp {self.pid.kp} ki {self.pid.ki} kd {self.pid.kd}, "
            f"max angle {math.degrees(self.max_angle):.1f} deg, ratio {self.ratio}")

    # -- parameters ----------------------------------------------------------
    def on_set_parameters(self, params):
        """Gains and limits can be tuned live: ros2 param set /marker_steering kp 1.5"""
        for param in params:
            if param.name in ("kp", "ki", "kd", "deadband"):
                setattr(self.pid, param.name, float(param.value))
                self.pid.reset()
            elif param.name == "max_angle":
                self.max_angle = self.pid.limit = float(param.value)
            elif param.name in ("stall_min_effort", "stall_movement"):
                setattr(self.stall, param.name[len("stall_"):], float(param.value))
            elif param.name in ("stall_timeout", "stall_hold"):
                setattr(self.stall, param.name[len("stall_"):] + "_s", float(param.value))
            elif param.name in ("ratio", "valid_angle", "measurement_timeout",
                                "target_timeout"):
                setattr(self, param.name, float(param.value))
        return SetParametersResult(successful=True)

    # -- straight-ahead pose -------------------------------------------------
    def load_center(self):
        try:
            with open(self.center_file) as f:
                values = yaml.safe_load(f)["center_rotation"]
            r = np.array(values, dtype=float).reshape(3, 3)
            if abs(np.linalg.det(r) - 1.0) > 1e-3:
                raise ValueError("not a rotation")
            self.get_logger().info(f"straight-ahead pose loaded from {self.center_file}")
            return r
        except FileNotFoundError:
            return None
        except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
            self.get_logger().error(f"ignoring {self.center_file}: {e}")
            return None

    def on_set_center(self, _request, response):
        now_s = self.now_s()
        poses = [r for t, r in self.recent if now_s - t <= 1.0]
        if len(poses) < 5:
            response.success = False
            response.message = (f"only {len(poses)} marker poses in the last second; need 5. "
                                "Is the marker visible and the camera TF available?")
            return response
        self.center = mean_rotation(poses)
        self.measured = None
        self.pid.reset()
        self.stall.reset()
        os.makedirs(os.path.dirname(self.center_file), exist_ok=True)
        with open(self.center_file, "w") as f:
            yaml.safe_dump({
                "center_rotation": [float(v) for v in self.center.flatten()],
                "frame": f"{self.base_frame} <- marker",
                "poses_averaged": len(poses),
            }, f)
        response.success = True
        response.message = f"straight ahead = {len(poses)} averaged poses, saved {self.center_file}"
        self.get_logger().info(response.message)
        return response

    # -- inputs --------------------------------------------------------------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def camera_rotation(self, frame):
        """R base<-camera optical frame. Static, so looked up once and kept."""
        frame = self.camera_frame or frame
        if frame in self.camera_rotations:
            return self.camera_rotations[frame]
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time(),
                                                timeout=Duration(seconds=0.0))
        except TransformException as e:
            self.get_logger().warn(
                f"no TF {self.base_frame} <- {frame} yet ({e}). robot_state_publisher "
                "(real.launch.py) and the RealSense driver must both run, or set "
                "camera_frame:=camera_optical_link", throttle_duration_sec=5.0)
            return None
        q = t.transform.rotation
        r = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        self.camera_rotations[frame] = r
        return r

    def on_pose(self, msg):
        r_base_camera = self.camera_rotation(msg.header.frame_id)
        if r_base_camera is None:
            return
        o = msg.pose.orientation
        try:
            r_base_marker = r_base_camera @ quaternion_to_matrix(o.x, o.y, o.z, o.w)
        except ValueError:
            return
        stamp_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.recent.append((stamp_s, r_base_marker))
        while self.recent and stamp_s - self.recent[0][0] > 2.0:
            self.recent.popleft()
        if self.center is None:
            return
        angle = steering_angle(r_base_marker, self.center, self.ratio)
        if abs(angle) > self.valid_angle:
            self.get_logger().warn(
                f"marker angle {math.degrees(angle):.1f} deg is past valid_angle: ignored. "
                "Misdetection, or the straight-ahead pose is wrong", throttle_duration_sec=2.0)
            return
        if self.measured is not None and stamp_s > self.measured_s:
            self.rate = (angle - self.measured) / (stamp_s - self.measured_s)
        self.measured, self.measured_s = angle, stamp_s

    def on_target(self, msg):
        self.target = msg
        self.target_rx_s = self.now_s()

    def measurement_ok(self, now_s):
        if self.center is None or self.measured is None:
            return False
        age = now_s - self.measured_s
        if age > self.measurement_timeout:
            self.get_logger().warn(
                f"marker angle is {age * 1000:.0f} ms old (limit "
                f"{self.measurement_timeout * 1000:.0f} ms): steering stopped",
                throttle_duration_sec=2.0)
            return False
        return True

    def target_angle(self):
        return clamp(self.target.steering_angle, -self.max_angle, self.max_angle)

    # -- outputs -------------------------------------------------------------
    def control(self):
        now_s = self.now_s()
        dt = 0.0 if self.last_control_s is None else clamp(now_s - self.last_control_s, 0.0, 0.1)
        self.last_control_s = now_s
        if self.target is None or now_s - self.target_rx_s > self.target_timeout:
            # Nothing to follow. Publish nothing, so the Teensy's own timeout acts.
            self.pid.reset()
            self.stall.reset()
            return

        speed = self.target.speed
        effort = 0.0
        if not self.measurement_ok(now_s):
            speed = 0.0
            self.pid.reset()
            self.stall.reset()
        elif self.teensy_mode != DbwStatus.MODE_AUTONOMOUS:
            # Manual or E-stop: the Teensy ignores this command. Keep the link fresh so the
            # switch to autonomous finds it, without winding up the integrator.
            self.pid.reset()
            self.stall.reset()
        else:
            effort = self.pid.update(self.target_angle(), self.measured, self.rate, dt)
            # A stall only stops the steering motor. It used to stop the car as well, and
            # on the ground, where the column turns slowly, that cut the drive every time
            # the steering worked hard (vehicle 3, 2026-12-19).
            effort = self.stall.update(effort, self.measured, now_s)

        msg = DbwCommand()
        msg.stamp = self.get_clock().now().to_msg()
        msg.steering_angle = float(effort)
        msg.speed = float(speed)
        self.command_pub.publish(msg)

    def on_teensy_status(self, msg):
        self.teensy_mode = msg.mode
        now_s = self.now_s()
        ok = self.measurement_ok(now_s)
        out = DbwStatus()
        out.stamp = msg.stamp
        out.wheel_speed = msg.wheel_speed
        out.drive_ticks = msg.drive_ticks
        out.mode = msg.mode
        out.steering_angle = float(self.measured) if ok else math.nan
        target_fresh = (self.target is not None and
                        now_s - self.target_rx_s <= self.target_timeout)
        out.steering_setpoint = float(self.target_angle()) if target_fresh else math.nan
        faults = msg.faults
        if self.center is None:
            faults |= DbwStatus.FAULT_CALIBRATION
        elif not ok:
            faults |= DbwStatus.FAULT_ENCODER
        if self.stall.stalled:
            faults |= DbwStatus.FAULT_STALL
        if ok and abs(self.measured) >= self.max_angle:
            faults |= DbwStatus.FAULT_AT_LIMIT
        out.faults = faults
        self.status_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MarkerSteering()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
