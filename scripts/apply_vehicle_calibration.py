#!/usr/bin/env python3
# Copyright 2026 MITT / MRider Team 3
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

"""Apply MITT_CAL_JSON output from calibrate_vehicle into vehicle_config.hpp.

Reads a `MITT_CAL_JSON {...}` line from a serial port, log file, or stdin,
validates all calibration bounds against firmware/vehicle/src/control.cpp,
updates only the target `vehicle<N>` block in vehicle_config.hpp, runs the
host C++ compile/control checks, shows `git diff`, and optionally flashes
with `--flash`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import select
import subprocess
import sys
import tempfile
import termios
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
VEHICLE_CONFIG_HPP = REPO_ROOT / "firmware" / "vehicle" / "src" / "vehicle_config.hpp"
VEHICLES_DIR = REPO_ROOT / "ros2_ws" / "src" / "mitt_description" / "config" / "vehicles"
JSON_PREFIX = "MITT_CAL_JSON "
SUPPORTED_VEHICLES = (1, 2, 3, 88)
ONE_TURN_RAD = 2.0 * math.pi


def extract_calibration_json(text: str) -> dict[str, Any]:
    """Return the last parsed MITT_CAL_JSON object from captured serial text.

    Args:
        text: Multi-line serial output containing at least one MITT_CAL_JSON line.

    Returns:
        Parsed JSON dictionary.
    """
    payload: str | None = None
    for raw_line in text.splitlines():
        idx = raw_line.find(JSON_PREFIX)
        if idx != -1:
            payload = raw_line[idx + len(JSON_PREFIX) :].strip()
    if payload is None:
        raise ValueError("No 'MITT_CAL_JSON {...}' line found in input")
    data = json.loads(payload)
    if not isinstance(data, dict):
        raise ValueError("MITT_CAL_JSON payload must be a JSON object")
    return data


def _require_finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def validate_calibration(data: dict[str, Any], allow_unverified: bool = False) -> dict[str, Any]:
    """Validate calibration JSON against firmware/vehicle/src/control.cpp invariants.

    Args:
        data: Parsed MITT_CAL_JSON dictionary (counts, rad/count, m/tick, m/s, us).
        allow_unverified: If True, allows polarity==0 or receiverFailsafeVerified==False.

    Returns:
        Normalized calibration dictionary.
    """
    vehicle = data.get("vehicle")
    if isinstance(vehicle, bool) or vehicle not in SUPPORTED_VEHICLES:
        raise ValueError(f"vehicle must be one of {SUPPORTED_VEHICLES}, got {vehicle!r}")

    steering = data.get("steering")
    drive = data.get("drive")
    if not isinstance(steering, dict) or not isinstance(drive, dict):
        raise ValueError("calibration must contain 'steering' and 'drive' objects")

    low = int(steering["lowCount"])
    center = int(steering["centerCount"])
    high = int(steering["highCount"])
    if not (0 <= low < center < high <= 4095):
        raise ValueError(
            f"steering counts must satisfy 0 <= low < center < high <= 4095 "
            f"(got low={low}, center={center}, high={high})"
        )

    rad_per_count = _require_finite(steering["radiansPerCount"], "steering.radiansPerCount")
    travel = abs(rad_per_count) * (high - low)
    if not (0.0 < travel <= ONE_TURN_RAD):
        raise ValueError(f"steering travel {travel:.4f} rad out of (0, 2*pi]")

    kp = _require_finite(steering["kp"], "steering.kp")
    ki = _require_finite(steering["ki"], "steering.ki")
    kd = _require_finite(steering["kd"], "steering.kd")
    if not (kp > 0.0 and ki >= 0.0 and kd >= 0.0):
        raise ValueError("steering PID gains must satisfy kp > 0, ki >= 0, kd >= 0")

    steer_max_us = int(steering["maxEffortUs"])
    if not (0 < steer_max_us <= 500):
        raise ValueError(f"steering.maxEffortUs must be in 1..500, got {steer_max_us}")

    steer_pol = int(steering["polarity"])
    if steer_pol not in (-1, 1) and not (allow_unverified and steer_pol == 0):
        raise ValueError(
            f"steering.polarity must be -1 or +1 (got {steer_pol}); run Step 5 or pass --allow-unverified"
        )

    meters_per_tick = _require_finite(drive["metersPerTick"], "drive.metersPerTick")
    if meters_per_tick <= 0.0:
        raise ValueError(f"drive.metersPerTick must be > 0 m/tick, got {meters_per_tick}")

    speed_limit = _require_finite(drive["speedLimitMps"], "drive.speedLimitMps")
    if not (0.0 < speed_limit <= 1.0):
        raise ValueError(f"drive.speedLimitMps must be in (0, 1.0] m/s, got {speed_limit}")

    effort_per_mps = _require_finite(drive["effortUsPerMps"], "drive.effortUsPerMps")
    slew_us_s = _require_finite(drive["slewUsPerSecond"], "drive.slewUsPerSecond")
    if effort_per_mps <= 0.0 or slew_us_s <= 0.0:
        raise ValueError("drive.effortUsPerMps and drive.slewUsPerSecond must be > 0")

    drive_max_us = int(drive["maxEffortUs"])
    if not (0 < drive_max_us <= 500):
        raise ValueError(f"drive.maxEffortUs must be in 1..500, got {drive_max_us}")

    drive_pol = int(drive["polarity"])
    if drive_pol not in (-1, 1) and not (allow_unverified and drive_pol == 0):
        raise ValueError(
            f"drive.polarity must be -1 or +1 (got {drive_pol}); run Step 5 or pass --allow-unverified"
        )

    encoder_reverse = drive["encoderReverse"]
    failsafe_ok = data["receiverFailsafeVerified"]
    if not isinstance(encoder_reverse, bool) or not isinstance(failsafe_ok, bool):
        raise ValueError("encoderReverse and receiverFailsafeVerified must be booleans")
    if not failsafe_ok and not allow_unverified:
        raise ValueError(
            "receiverFailsafeVerified is false; complete Step 4 or pass --allow-unverified"
        )

    left_deg = _require_finite(data.get("leftDeg", 0.0), "leftDeg")
    right_deg = _require_finite(data.get("rightDeg", 0.0), "rightDeg")

    return {
        "vehicle": vehicle,
        "leftDeg": left_deg,
        "rightDeg": right_deg,
        "steering": {
            "lowCount": low,
            "centerCount": center,
            "highCount": high,
            "radiansPerCount": rad_per_count,
            "kp": kp,
            "ki": ki,
            "kd": kd,
            "maxEffortUs": steer_max_us,
            "polarity": steer_pol,
        },
        "drive": {
            "metersPerTick": meters_per_tick,
            "speedLimitMps": speed_limit,
            "effortUsPerMps": effort_per_mps,
            "slewUsPerSecond": slew_us_s,
            "maxEffortUs": drive_max_us,
            "polarity": drive_pol,
            "encoderReverse": encoder_reverse,
        },
        "receiverFailsafeVerified": failsafe_ok,
    }


def render_vehicle_block(cal: dict[str, Any]) -> str:
    """Render the C++ constexpr VehicleConfig block for one vehicle.

    Args:
        cal: Validated calibration dictionary.

    Returns:
        C++ block text including BEGIN/END marker comments.
    """
    v = cal["vehicle"]
    s = cal["steering"]
    d = cal["drive"]
    enc_rev = "true" if d["encoderReverse"] else "false"
    fs_ok = "true" if cal["receiverFailsafeVerified"] else "false"
    return (
        f"// BEGIN vehicle{v}\n"
        f"constexpr VehicleConfig vehicle{v} = []() {{\n"
        f"    VehicleConfig cfg{{}};\n"
        f"    cfg.steering.lowCount = {s['lowCount']};\n"
        f"    cfg.steering.centerCount = {s['centerCount']};\n"
        f"    cfg.steering.highCount = {s['highCount']};\n"
        f"    cfg.steering.radiansPerCount = {s['radiansPerCount']:.7f}f;\n"
        f"    cfg.steering.kp = {s['kp']:.1f}f;\n"
        f"    cfg.steering.ki = {s['ki']:.1f}f;\n"
        f"    cfg.steering.kd = {s['kd']:.1f}f;\n"
        f"    cfg.steering.maxEffortUs = {s['maxEffortUs']};\n"
        f"    cfg.steering.polarity = {s['polarity']};\n"
        f"    cfg.drive.metersPerTick = {d['metersPerTick']:.7f}f;\n"
        f"    cfg.drive.speedLimitMps = {d['speedLimitMps']:.2f}f;\n"
        f"    cfg.drive.effortUsPerMps = {d['effortUsPerMps']:.2f}f;\n"
        f"    cfg.drive.slewUsPerSecond = {d['slewUsPerSecond']:.1f}f;\n"
        f"    cfg.drive.maxEffortUs = {d['maxEffortUs']};\n"
        f"    cfg.drive.polarity = {d['polarity']};\n"
        f"    cfg.drive.encoderReverse = {enc_rev};\n"
        f"    cfg.receiverFailsafeVerified = {fs_ok};\n"
        f"    return cfg;\n"
        f"}}();\n"
        f"// END vehicle{v}"
    )


def patch_vehicle_config_text(source_text: str, cal: dict[str, Any]) -> str:
    """Replace only the target vehicle<N> marker block in vehicle_config.hpp text.

    Args:
        source_text: Existing contents of vehicle_config.hpp.
        cal: Validated calibration dictionary.

    Returns:
        Updated file text.
    """
    v = cal["vehicle"]
    pattern = re.compile(
        rf"// BEGIN vehicle{v}\n.*?// END vehicle{v}",
        flags=re.DOTALL,
    )
    if not pattern.search(source_text):
        raise ValueError(f"Markers '// BEGIN vehicle{v}' .. '// END vehicle{v}' not found")
    replacement = render_vehicle_block(cal)
    return pattern.sub(lambda _: replacement, source_text, count=1)


def check_yaml_steer_limit(cal: dict[str, Any], vehicles_dir: Path = VEHICLES_DIR) -> str | None:
    """Cross-check calibrated lock angles (deg) against vehicle<N>.yaml steer_limit_deg.

    Args:
        cal: Validated calibration dictionary.
        vehicles_dir: Directory containing vehicle<N>.yaml overlays.

    Returns:
        Warning string if divergence > 1.5 deg, else None.
    """
    yaml_path = vehicles_dir / f"vehicle{cal['vehicle']}.yaml"
    if not yaml_path.is_file():
        return None
    match = re.search(
        r"^\s*steer_limit_deg\s*:\s*([0-9]+(?:\.[0-9]+)?)",
        yaml_path.read_text(encoding="utf-8"),
        flags=re.MULTILINE,
    )
    if not match:
        return None
    yaml_deg = float(match.group(1))
    cal_max = max(cal["leftDeg"], cal["rightDeg"])
    if cal_max > 0.0 and abs(cal_max - yaml_deg) > 1.5:
        return (
            f"WARNING: calibrated max lock ({cal_max:.1f} deg) differs from "
            f"{yaml_path.name} steer_limit_deg ({yaml_deg:.1f} deg) by > 1.5 deg"
        )
    return None


def read_calibration_from_serial(port: str, timeout_s: float) -> str:
    """Request and read a MITT_CAL_JSON line from a Teensy serial port at 115200 8N1.

    Args:
        port: Serial device path (e.g. /dev/ttyACM0).
        timeout_s: Maximum wait duration in seconds.

    Returns:
        Captured text containing the MITT_CAL_JSON line.
    """
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # iflag
        attrs[1] = 0  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0  # lflag (raw)
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        os.write(fd, b"p\n")

        chunks: list[bytes] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                continue
            chunks.append(chunk)
            text = b"".join(chunks).decode("utf-8", errors="replace")
            if JSON_PREFIX in text and "\n" in text[text.find(JSON_PREFIX) :]:
                return text
        raise TimeoutError(f"Timed out after {timeout_s:.1f} s waiting for {JSON_PREFIX.strip()} on {port}")
    finally:
        os.close(fd)


def verify_host_cpp(vehicle: int) -> None:
    """Compile vehicle_config.hpp for vehicle N and run host control regression tests.

    Args:
        vehicle: Vehicle number (1, 2, 3, or 88).
    """
    src_dir = REPO_ROOT / "firmware" / "vehicle" / "src"
    test_cpp = REPO_ROOT / "firmware" / "vehicle" / "tests" / "control_test.cpp"
    control_cpp = src_dir / "control.cpp"

    with tempfile.TemporaryDirectory() as tmp:
        probe = Path(tmp) / "probe.cpp"
        probe.write_text('#include "vehicle_config.hpp"\nint main() { return 0; }\n', encoding="utf-8")
        subprocess.run(
            [
                "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                f"-DMITT_VEHICLE={vehicle}", "-I", str(src_dir),
                str(probe), str(control_cpp), "-o", str(Path(tmp) / "probe"),
            ],
            check=True,
        )
        ctrl_bin = Path(tmp) / "mitt-control"
        subprocess.run(
            [
                "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-fsanitize=undefined", "-fno-sanitize-recover=undefined",
                "-I", str(src_dir), str(control_cpp), str(test_cpp), "-o", str(ctrl_bin),
            ],
            check=True,
        )
        subprocess.run([str(ctrl_bin)], check=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    src_group = parser.add_mutually_exclusive_group(required=True)
    src_group.add_argument("--port", help="Teensy serial port (e.g. /dev/ttyACM0)")
    src_group.add_argument("--file", help="Captured serial log path, or '-' for stdin")
    parser.add_argument("--timeout", type=float, default=15.0, help="Serial wait timeout in seconds")
    parser.add_argument(
        "--allow-unverified",
        action="store_true",
        help="Allow writing even when polarity==0 or receiverFailsafeVerified==false",
    )
    parser.add_argument("--dry-run", action="store_true", help="Validate and print block without editing files")
    parser.add_argument("--skip-host-test", action="store_true", help="Skip host g++ verification")
    parser.add_argument(
        "--flash",
        action="store_true",
        help="Run 'pio run -e vehicle<N> -t upload' after updating and verifying vehicle_config.hpp",
    )
    args = parser.parse_args(argv)

    if args.port:
        raw_text = read_calibration_from_serial(args.port, args.timeout)
    elif args.file == "-":
        raw_text = sys.stdin.read()
    else:
        raw_text = Path(args.file).read_text(encoding="utf-8")

    cal = validate_calibration(extract_calibration_json(raw_text), allow_unverified=args.allow_unverified)
    warning = check_yaml_steer_limit(cal)
    if warning:
        print(warning, file=sys.stderr)

    if args.dry_run:
        print(render_vehicle_block(cal))
        return 0

    current = VEHICLE_CONFIG_HPP.read_text(encoding="utf-8")
    updated = patch_vehicle_config_text(current, cal)
    VEHICLE_CONFIG_HPP.write_text(updated, encoding="utf-8")
    print(f"Updated vehicle{cal['vehicle']} in {VEHICLE_CONFIG_HPP.relative_to(REPO_ROOT)}")

    if not args.skip_host_test:
        verify_host_cpp(cal["vehicle"])
        print("Host C++ compile & control regression tests: PASS")

    diff = subprocess.run(
        ["git", "diff", "--", str(VEHICLE_CONFIG_HPP.relative_to(REPO_ROOT))],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
    )
    if diff.stdout.strip():
        print("\n--- git diff ---")
        print(diff.stdout, end="")

    if args.flash:
        env_name = f"vehicle{cal['vehicle']}"
        print(f"\nFlashing firmware/vehicle (-e {env_name})...")
        subprocess.run(
            ["pio", "run", "-e", env_name, "-t", "upload"],
            cwd=str(REPO_ROOT / "firmware" / "vehicle"),
            check=True,
        )
    else:
        print(
            f"\nReview the diff above, then flash with:\n"
            f"  cd firmware/vehicle && pio run -e vehicle{cal['vehicle']} -t upload"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
