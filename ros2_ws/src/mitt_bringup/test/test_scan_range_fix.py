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


# --- fixed-size resampling (vehicle 3 RPLIDAR, 2026-12-19) -------------------
# Measured on vehicle 3: 306..311 beams per scan at 1.042 deg spacing from
# -167.2 deg. slam_toolbox drops every scan whose size differs from the first.
RAW_INC = math.radians(1.042)
RAW_MIN = math.radians(-167.2)


def test_bins_for_increment_is_never_finer_than_the_lidar():
    mod = _load_scan_range_fix()
    bins = mod.bins_for_increment(RAW_INC)
    assert bins == 345
    assert 2.0 * math.pi / bins >= RAW_INC
    assert mod.bins_for_increment(math.radians(1.0)) == 360


def test_scans_of_different_sizes_come_out_identical_in_shape():
    mod = _load_scan_range_fix()
    shapes = set()
    for n in (306, 308, 311):
        out, inten, amin, amax, inc = mod.resample_fixed(
            [2.0] * n, [10.0] * n, RAW_MIN, RAW_INC, 0.15, 12.0, 345)
        assert len(out) == len(inten) == 345
        shapes.add((len(out), round(amin, 12), round(amax, 12), round(inc, 12)))
    assert len(shapes) == 1
    (_, amin, amax, inc), = shapes
    assert amin == round(-math.pi, 12)
    assert abs(amax - (-math.pi + 344 * inc)) < 1e-9


def test_beam_lands_in_the_sector_of_its_angle():
    mod = _load_scan_range_fix()
    bins = 360
    inc = 2.0 * math.pi / bins
    # Beams at 0, +90 and -179.9 deg (the last wraps to the -180 sector).
    ranges = [1.0, 2.0, 3.0]
    angles = [0.0, math.pi / 2.0, math.radians(-179.9)]
    for r, a in zip(ranges, angles):
        out, _, amin, _, _ = mod.resample_fixed([r], [], a, 0.0, 0.15, 12.0, bins)
        k = [i for i, v in enumerate(out) if math.isfinite(v)]
        assert len(k) == 1 and out[k[0]] == r
        assert abs((amin + k[0] * inc) - a) <= inc / 2.0 + 1e-9
    out, _, _, _, _ = mod.resample_fixed([4.0], [], math.radians(179.9), 0.0, 0.15, 12.0, bins)
    assert out[0] == 4.0   # +179.9 deg is next to -180 deg: same sector 0


def test_nearest_return_wins_and_invalid_beams_are_ignored():
    mod = _load_scan_range_fix()
    step = math.radians(0.2)   # five beams inside one 1-deg sector
    ranges = [3.0, 1.5, float("inf"), float("nan"), 0.05]
    out, inten, _, _, _ = mod.resample_fixed(
        ranges, [1.0, 2.0, 3.0, 4.0, 5.0], -step * 2, step, 0.15, 12.0, 360)
    finite = [(i, v) for i, v in enumerate(out) if math.isfinite(v)]
    assert finite == [(180, 1.5)]   # sector of 0 deg; 0.05 m is under range_min
    assert inten[180] == 2.0
    assert sum(math.isinf(v) for v in out) == 359


def test_mask_still_works_on_a_resampled_scan():
    mod = _load_scan_range_fix()
    # laser yaw pi: angle 0 points rearward. A 0.705 m return dead astern of the
    # LiDAR hits the camera arch and must still be masked after re-binning.
    out, _, amin, _, inc = mod.resample_fixed(
        [0.705, 1.50], [], 0.0, math.pi, 0.15, 12.0, 360)
    masked = mod.mask_footprint_ranges(out, amin, inc, 0.15, 12.0, TX, TY, math.pi, *FP)
    assert math.isnan(masked[180])      # angle 0: rearward, inside the footprint
    assert masked[0] == 1.50            # angle -180 = +180: forward, kept
