"""
ROS-free parts of marker_steering.py, so they can be tested without a graph.

Angles are radians, positive to the left (REP-103). Effort is normalized: +1 drives the
steering motor at the Teensy's full steering.maxEffortUs toward a positive angle.
"""

import math

import numpy as np


def clamp(value, low, high):
    return max(low, min(high, value))


def sign(value):
    return (value > 0) - (value < 0)


def quaternion_to_matrix(x, y, z, w):
    """3x3 rotation matrix for a quaternion. Normalizes first."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0 or not math.isfinite(n):
        raise ValueError("invalid quaternion")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mean_rotation(rotations):
    """Average of rotation matrices, projected back onto a rotation (SVD)."""
    u, _, vt = np.linalg.svd(np.mean(np.asarray(rotations), axis=0))
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] = -u[:, -1]
        r = u @ vt
    return r


def steering_angle(r_base_marker, r_base_center, ratio=1.0):
    """
    Road-wheel angle from the marker's orientation in base_link.

    The rotation that takes the straight-ahead marker pose to the current one, expressed in
    base_link, is a rotation about the steering axis. Its component about base_link z is
    the steering angle (times ratio: marker rotation per road-wheel rotation). The camera's
    own mounting angle drops out because both poses went through the same camera TF.
    """
    r_rel = r_base_marker @ r_base_center.T
    return ratio * math.atan2(r_rel[1, 0], r_rel[0, 0])


class Pid:
    """Position loop on the measured angle. Same shape as the firmware's steeringEffort."""

    def __init__(self, kp, ki, kd, deadband, limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.deadband = deadband
        self.limit = limit
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, target, measured, rate, dt):
        error = target - measured
        if abs(error) <= self.deadband:
            self.integral = 0.0
            return 0.0
        next_integral = clamp(self.integral + self.ki * error * dt, -1.0, 1.0)
        proportional = self.kp * error - self.kd * rate
        next_effort = proportional + next_integral
        # Anti-windup: only keep integrating while that does not push further into saturation.
        if abs(next_effort) <= 1.0 or (next_effort > 0) != (error > 0):
            self.integral = next_integral
        effort = clamp(proportional + self.integral, -1.0, 1.0)
        # Never push further past a steering limit.
        if (measured >= self.limit and effort > 0) or (measured <= -self.limit and effort < 0):
            self.integral = 0.0
            return 0.0
        return effort


class StallGuard:
    """
    Effort that does not move the measured angle: stop pushing that way.

    Protects the motor at the mechanical stops, which is where a wrong sign anywhere in
    the loop ends up. After hold_s it tries again; reversing the effort clears it at once.
    """

    def __init__(self, min_effort, movement, timeout_s, hold_s):
        self.min_effort = min_effort
        self.movement = movement
        self.timeout_s = timeout_s
        self.hold_s = hold_s
        self.reset()

    def reset(self):
        self.stalled = False
        self.tracking = False
        self.direction = 0
        self.started_s = 0.0
        self.start_angle = 0.0
        self.stalled_s = 0.0

    def update(self, effort, angle, now_s):
        if self.stalled:
            if sign(effort) == self.direction and now_s - self.stalled_s < self.hold_s:
                return 0.0
            self.stalled = False
            self.tracking = False
        if abs(effort) < self.min_effort:
            self.tracking = False
            return effort
        direction = sign(effort)
        if (not self.tracking or direction != self.direction or
                abs(angle - self.start_angle) >= self.movement):
            self.tracking = True
            self.direction = direction
            self.started_s = now_s
            self.start_angle = angle
            return effort
        if now_s - self.started_s >= self.timeout_s:
            self.stalled = True
            self.stalled_s = now_s
            self.tracking = False
            return 0.0
        return effort
