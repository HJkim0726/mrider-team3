#!/usr/bin/env python3
"""Unit tests for scripts/apply_vehicle_calibration.py."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import apply_vehicle_calibration as avc


def sample_payload(**overrides: object) -> dict[str, object]:
    base: dict[str, object] = {
        "vehicle": 3,
        "leftDeg": 20.0,
        "rightDeg": 20.0,
        "steering": {
            "lowCount": 1700,
            "centerCount": 2000,
            "highCount": 2300,
            "radiansPerCount": 0.0011636,
            "kp": 350.0,
            "ki": 0.0,
            "kd": 15.0,
            "maxEffortUs": 180,
            "polarity": 1,
        },
        "drive": {
            "metersPerTick": 0.0170068,
            "speedLimitMps": 0.60,
            "effortUsPerMps": 200.0,
            "slewUsPerSecond": 400.0,
            "maxEffortUs": 180,
            "polarity": -1,
            "encoderReverse": True,
        },
        "receiverFailsafeVerified": True,
    }
    base.update(overrides)
    return base


class ApplyVehicleCalibrationTest(unittest.TestCase):
    def test_extracts_last_json_line(self) -> None:
        first = sample_payload(vehicle=1)
        second = sample_payload(vehicle=3)
        log = (
            "menu output...\n"
            f"MITT_CAL_JSON {json.dumps(first)}\n"
            "more lines...\n"
            f"MITT_CAL_JSON {json.dumps(second)}\n"
        )
        parsed = avc.extract_calibration_json(log)
        self.assertEqual(parsed["vehicle"], 3)

    def test_rejects_unverified_by_default_and_accepts_with_flag(self) -> None:
        payload = sample_payload(receiverFailsafeVerified=False)
        with self.assertRaises(ValueError):
            avc.validate_calibration(payload, allow_unverified=False)
        ok = avc.validate_calibration(payload, allow_unverified=True)
        self.assertFalse(ok["receiverFailsafeVerified"])

    def test_rejects_wrapped_steering_and_excess_speed(self) -> None:
        bad_steer = sample_payload()
        bad_steer["steering"]["centerCount"] = 1600  # type: ignore[index]
        with self.assertRaises(ValueError):
            avc.validate_calibration(bad_steer)

        bad_speed = sample_payload()
        bad_speed["drive"]["speedLimitMps"] = 1.5  # type: ignore[index]
        with self.assertRaises(ValueError):
            avc.validate_calibration(bad_speed)

    def test_patches_only_target_vehicle_block(self) -> None:
        original = avc.VEHICLE_CONFIG_HPP.read_text(encoding="utf-8")
        cal = avc.validate_calibration(sample_payload())
        patched = avc.patch_vehicle_config_text(original, cal)
        self.assertIn("constexpr VehicleConfig vehicle1{};", patched)
        self.assertIn("constexpr VehicleConfig vehicle2{};", patched)
        self.assertIn("constexpr VehicleConfig vehicle88{};", patched)
        self.assertIn("cfg.steering.lowCount = 1700;", patched)
        self.assertIn("cfg.drive.metersPerTick = 0.0170068f;", patched)
        self.assertIn("cfg.drive.polarity = -1;", patched)
        self.assertIn("cfg.receiverFailsafeVerified = true;", patched)

    def test_yaml_cross_check_warns_on_divergence(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            (tmp_dir / "vehicle3.yaml").write_text("steer_limit_deg: 20.0\n", encoding="utf-8")
            ok_cal = avc.validate_calibration(sample_payload(leftDeg=20.5, rightDeg=19.8))
            self.assertIsNone(avc.check_yaml_steer_limit(ok_cal, tmp_dir))

            warn_cal = avc.validate_calibration(sample_payload(leftDeg=24.0, rightDeg=20.0))
            warning = avc.check_yaml_steer_limit(warn_cal, tmp_dir)
            self.assertIsNotNone(warning)
            assert warning is not None
            self.assertIn("steer_limit_deg", warning)


if __name__ == "__main__":
    unittest.main()
