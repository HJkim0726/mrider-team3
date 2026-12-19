# Copyright 2026 Team 3 (MITT)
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

"""Unit tests for TF-aware LiDAR footprint masking in scan_range_fix.py."""

import importlib.util
import math
import os


def _load_scan_range_fix():
    path = os.path.normpath(os.path.join(
        os.path.dirname(__file__), "..", "scripts", "scan_range_fix.py"))
    spec = importlib.util.spec_from_file_location("scan_range_fix", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# Vehicle 3 footprint bounds in base_link (with 3 cm margin):
#   x in [-0.23, +0.76], y in [-0.29, +0.29]
# laser_link in base_link: (+0.585, 0.0)
FP = (-0.23, 0.76, -0.29, 0.29)
TX, TY = 0.585, 0.0


def test_masks_rear_camera_mount_and_laptop_when_yaw_zero():
    mod = _load_scan_range_fix()
    # 4 beams at angles [0 (front), pi/2 (left), pi (rear), 3pi/2 (right)]
    # Rear beam 0.705 m hits camera arch at base_link (-0.120, 0.0) -> masked
    # Front beam 1.50 m hits wall at base_link (+2.085, 0.0) -> kept
    # Left beam 0.50 m hits wall at base_link (+0.585, +0.50) -> kept
    # Right beam 0.20 m hits inside body at base_link (+0.585, -0.20) -> masked
    ranges = [1.50, 0.50, 0.705, 0.20]
    out = mod.mask_footprint_ranges(
        ranges, 0.0, math.pi / 2.0, 0.15, 12.0, TX, TY, 0.0, *FP)
    assert out[0] == 1.50
    assert out[1] == 0.50
    assert math.isnan(out[2])
    assert math.isnan(out[3])


def test_masks_same_rear_mount_when_lidar_yaw_is_pi():
    mod = _load_scan_range_fix()
    # With lidar.yaw = pi, laser_link +X points REARWARD in base_link:
    # Beam at angle 0 (r=0.705) hits rear camera arch (-0.120, 0) -> MUST be masked!
    # Beam at angle pi (r=1.50) hits front obstacle (+2.085, 0) -> MUST be kept!
    ranges = [0.705, 0.50, 1.50, 0.20]
    out = mod.mask_footprint_ranges(
        ranges, 0.0, math.pi / 2.0, 0.15, 12.0, TX, TY, math.pi, *FP)
    assert math.isnan(out[0])
    assert out[1] == 0.50
    assert out[2] == 1.50
    assert math.isnan(out[3])


def test_preserves_invalid_and_out_of_range_beams():
    mod = _load_scan_range_fix()
    ranges = [float("inf"), float("nan"), 0.05, 15.0]
    out = mod.mask_footprint_ranges(
        ranges, 0.0, math.pi / 2.0, 0.15, 12.0, TX, TY, 0.0, *FP)
    assert math.isinf(out[0])
    assert math.isnan(out[1])
    assert out[2] == 0.05
    assert out[3] == 15.0


def test_quat_to_yaw():
    mod = _load_scan_range_fix()
    assert abs(mod.quat_to_yaw(0.0, 0.0, 0.0, 1.0)) < 1e-9
    assert abs(abs(mod.quat_to_yaw(0.0, 0.0, 1.0, 0.0)) - math.pi) < 1e-6
