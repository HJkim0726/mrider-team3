import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from marker_steering_core import (  # noqa: E402
    Pid, StallGuard, mean_rotation, quaternion_to_matrix, steering_angle)


def rot(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def rpy(roll, pitch, yaw):
    """URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return rot([0, 0, 1], yaw) @ rot([0, 1, 0], pitch) @ rot([1, 0, 0], roll)


# vehicle3: D455 pitched 19 deg down (vehicle3_sensors.yaml), then the optical frame.
R_BASE_OPTICAL = rpy(0, 0.3316, 0) @ rpy(-math.pi / 2, 0, -math.pi / 2)
# Marker on the wheel, facing back at the camera: marker z toward -x, marker y up, so
# marker x (right as the camera sees it) is the vehicle's right, -y.
R_BASE_MARKER_STRAIGHT = np.column_stack([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]).astype(float)
assert np.linalg.det(R_BASE_MARKER_STRAIGHT) == pytest.approx(1.0)


def observed(delta, axis=(0, 0, 1)):
    """What the detector reports (camera optical frame) with the wheel turned by delta."""
    return R_BASE_OPTICAL.T @ rot(axis, delta) @ R_BASE_MARKER_STRAIGHT


@pytest.mark.parametrize("delta_deg", [-18.0, -5.0, 0.0, 0.5, 7.0, 20.0])
def test_angle_through_the_camera_tf(delta_deg):
    delta = math.radians(delta_deg)
    r_base_marker = R_BASE_OPTICAL @ observed(delta)
    assert steering_angle(r_base_marker, R_BASE_MARKER_STRAIGHT) == pytest.approx(delta, abs=1e-9)


def test_left_is_positive_and_ratio_scales():
    left = R_BASE_OPTICAL @ observed(math.radians(10))
    assert steering_angle(left, R_BASE_MARKER_STRAIGHT) > 0
    assert steering_angle(left, R_BASE_MARKER_STRAIGHT, ratio=-1.0) < 0


def test_tilted_steering_axis_still_close():
    # A kingpin tilted 8 deg from vertical: the angle about base z is within 1%.
    axis = (math.sin(math.radians(8)), 0, math.cos(math.radians(8)))
    delta = math.radians(15)
    r_base_marker = R_BASE_OPTICAL @ observed(delta, axis)
    assert steering_angle(r_base_marker, R_BASE_MARKER_STRAIGHT) == pytest.approx(delta, rel=0.01)


def test_quaternion_to_matrix():
    s = math.sqrt(0.5)
    assert quaternion_to_matrix(0, 0, s, s) == pytest.approx(rot([0, 0, 1], math.pi / 2))
    assert quaternion_to_matrix(0, 0, 2 * s, 2 * s) == pytest.approx(rot([0, 0, 1], math.pi / 2))
    with pytest.raises(ValueError):
        quaternion_to_matrix(0, 0, 0, 0)


def test_mean_rotation_averages_noise():
    rng = np.random.default_rng(1)
    noisy = [rot(rng.normal(size=3), math.radians(1.0)) @ R_BASE_MARKER_STRAIGHT
             for _ in range(50)]
    mean = mean_rotation(noisy)
    assert np.linalg.det(mean) == pytest.approx(1.0)
    assert steering_angle(mean, R_BASE_MARKER_STRAIGHT) == pytest.approx(0, abs=math.radians(0.3))


def test_pid_deadband_sign_and_saturation():
    pid = Pid(kp=2.0, ki=0.0, kd=0.0, deadband=math.radians(1), limit=0.30)
    assert pid.update(0.01, 0.0, 0.0, 0.02) == 0.0                 # inside 1 deg
    assert pid.update(0.10, 0.0, 0.0, 0.02) == pytest.approx(0.2)  # left of target -> +
    assert pid.update(-0.10, 0.0, 0.0, 0.02) == pytest.approx(-0.2)
    assert pid.update(0.30, -0.30, 0.0, 0.02) == 1.0               # clamped


def test_pid_never_pushes_past_the_limit():
    pid = Pid(kp=2.0, ki=0.0, kd=0.0, deadband=0.0, limit=0.30)
    assert pid.update(0.30, 0.31, 0.0, 0.02) < 0      # overshoot: pulls back
    pid.limit = 0.25                                  # target beyond a tightened limit
    assert pid.update(0.30, 0.26, 0.0, 0.02) == 0.0
    assert pid.update(-0.30, -0.26, 0.0, 0.02) == 0.0


def test_pid_integral_does_not_wind_up_in_saturation():
    pid = Pid(kp=10.0, ki=5.0, kd=0.0, deadband=0.0, limit=0.30)
    for _ in range(500):
        assert pid.update(0.30, 0.0, 0.0, 0.02) == 1.0
    assert pid.integral == 0.0          # saturated by P alone: nothing accumulated
    pid = Pid(kp=1.0, ki=5.0, kd=0.0, deadband=0.0, limit=0.30)
    for _ in range(10):
        pid.update(0.05, 0.0, 0.0, 0.02)
    assert 0 < pid.integral < 1.0       # small error: integrates


def test_stall_guard():
    guard = StallGuard(min_effort=0.3, movement=0.035, timeout_s=0.5, hold_s=1.0)
    t = 0.0
    # Pushing without moving: cut after 0.5 s, held off for 1 s.
    while t < 0.49:
        assert guard.update(0.8, 0.2, t) == 0.8
        t += 0.02
    assert guard.update(0.8, 0.2, 0.52) == 0.0 and guard.stalled
    assert guard.update(0.8, 0.2, 1.0) == 0.0
    # Reversing clears it at once.
    assert guard.update(-0.5, 0.2, 1.1) == -0.5 and not guard.stalled
    # Retried after the hold.
    guard.reset()
    assert guard.update(0.8, 0.2, 0.0) == 0.8
    assert guard.update(0.8, 0.2, 0.6) == 0.0
    assert guard.update(0.8, 0.2, 1.7) == 0.8 and not guard.stalled


def test_stall_guard_ignores_moving_and_small_effort():
    guard = StallGuard(min_effort=0.3, movement=0.035, timeout_s=0.5, hold_s=1.0)
    angle = 0.0
    for i in range(100):                    # moving 1 deg every 0.1 s
        angle += math.radians(0.2)
        assert guard.update(0.8, angle, i * 0.02) == 0.8
    for i in range(100):                    # too small to count
        assert guard.update(0.1, 0.2, 2.0 + i * 0.02) == 0.1
    assert not guard.stalled
