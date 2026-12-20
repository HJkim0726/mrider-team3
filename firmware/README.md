# Firmware

## Vehicle firmware

[`vehicle/`](vehicle/) is the Teensy 4.1 DBW application. PlatformIO builds one image per
vehicle. The current profiles allow sensor and USB checks with both PWM outputs held at
1500 µs and the relay in STOCK. Fill the vehicle's measured profile in
[`vehicle_config.hpp`](vehicle/src/vehicle_config.hpp) before arming. Each profile groups
steering calibration, drive calibration and receiver failsafe verification.

| File | Responsibility |
|---|---|
| [`main.cpp`](vehicle/src/main.cpp) | 5 ms control timer, snapshots between timer and foreground, watchdog acknowledgement |
| [`board.cpp`](vehicle/src/board.cpp) | AS5600, quadrature counter, i-BUS, E-stop sense, PWM, relay gate, watchdog |
| [`control.cpp`](vehicle/src/control.cpp) | Arming and authority, steering PID, stall/limits, traction ramp and direction interlock |
| [`imu.cpp`](vehicle/src/imu.cpp) | BNO085 reports on the second I²C bus, freshness and sample assembly |
| [`ros.cpp`](vehicle/src/ros.cpp) | Agent session and clock, typed command, DBW status and IMU |

The timer reads the AS5600 with a bounded transaction per register and applies the
controller's `Actuation` result to PWM and the relay. USB and BNO085 I/O run in the foreground.
The ROS publisher receives `ControlFeedback` with measured state and faults. The foreground feeds the hardware watchdog
after observing a new completed control iteration. The hardware PWM starts at 50 Hz.
The 200 Hz figure refers to steering sensing and control.

### Build and flash

On Linux with Python 3.11, Git and a C/C++ toolchain, install PlatformIO in its standard
virtual environment. The micro-ROS builder uses that environment's Colcon and CMake.
From the repository root:

```bash
python3.11 -m venv ~/.platformio/penv
source ~/.platformio/penv/bin/activate
pip install platformio==6.1.19 cmake==3.30.9
pio run -d firmware/vehicle -e vehicle3
pio run -d firmware/vehicle -e vehicle3 -t upload
```

Use `vehicle1`, `vehicle2`, `vehicle3` or `vehicle88` to match the car.
The Teensy sets DDS domain `10 + vehicle number`. The local `mitt_msgs` package is
built into the micro-ROS library. When editing those messages, run
`pio run -d firmware/vehicle -e vehicle3 -t clean_microros` before rebuilding.

With the motor driver disconnected, run a Humble Agent on the host and source the built
ROS 2 workspace. Replace the example serial device with the connected Teensy port.

```bash
# Terminal 1
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200

# Terminal 2, from the repository root
MITT_VEHICLE=3 source ros2_ws/setup_env.sh
ros2 topic echo /mitt/dbw/status --once
ros2 topic hz /mitt/dbw/status
ros2 topic hz /imu/data
```

The command uses the latest best-effort sample and a host-clock timestamp. Status and IMU
publish with best-effort QoS and micro-ROS session timestamps. Until the corresponding
calibration is present, measured angle and speed are reported as NaN. The cumulative
quadrature count is still available. A failed or stale IMU report is omitted.
Full `real.launch.py` still requires the host-side `mitt_hardware` plugin.

### Vehicle configuration and bring-up

- Measure non-wrapping AS5600 limits and center, signed radians/count, and signed
  metres/tick from a rollout. Use the isolated bench tests to establish motor polarity,
  bounded steering gains, and the drive speed-to-effort scale. Record these per vehicle.
  The runtime loads the flashed profile at boot.
- `steering.effortCommand` moves the steering loop to the laptop (vehicle 3, 2026-12-19:
  the AS5600 was not usable). The Teensy sends the motor driver the RC stick in manual,
  steering the same way as CH5's direct path (`polarity` is not applied to it), and the
  command's steering field read as left-positive effort, -1..1 of `maxEffortUs`, through
  `polarity`, in autonomous. It has
  no angle, so it raises no encoder, at-limit or stall fault and does not center on a stale
  command; it drops the relay at once. The topics become `/mitt/dbw/effort_command` and
  `/mitt/dbw/teensy_status`. On the laptop, `mitt_control/scripts/marker_steering.py`
  measures the angle from an ArUco marker, runs the PID, makes those judgments, and
  republishes `/mitt/dbw/status` for `mitt_hardware`.
- CH1 and CH2 are steering and throttle, with positive stick displacement mapped to
  positive joint angle and forward speed. CH5 is the wired MUX select. CH6 is a
  three-position switch at nominal 1000 (kill), 1500 (manual) and 2000 µs (autonomous).
  Set receiver RF-loss output to kill with neutral sticks, and verify the actual
  i-BUS and PWM behavior with the transmitter off before setting
  `receiverFailsafeVerified`. Continued valid i-BUS frames alone do not establish an RF link.
- To arm, set CH5 to Teensy, center both sticks and move CH6 from kill to manual after
  SENSE has been high for one second. Select autonomous with centered sticks and a fresh
  command. A stick override requires switching back through manual before selecting
  autonomous again. CH5 can route RC directly while the DBW relays are energized.
- SENSE loss forces both channels to 1500 µs and drops the relay. A stale autonomous
  command neutralizes traction and gives healthy steering up to 700 ms to center before
  releasing the relay. Invalid steering, RC loss, timing fault and CH6 kill release the relay
  immediately. The driver hardware E-stop and signal MUX have independent paths.
- Confirm neutral pulse widths and response under load with a scope, then test watchdog
  reset, transmitter loss, both override paths, and unplugged AS5600/BNO085/USB at the bench.
  Measure the control deadline and topic rates on the board. The current harness has
  no logic-battery voltage or driver-current feedback input.

Run the control regression tests on a host without a Teensy:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
  -fno-sanitize-recover=undefined \
  -I firmware/vehicle/src firmware/vehicle/src/control.cpp \
  firmware/vehicle/tests/control_test.cpp -o /tmp/mitt-control
/tmp/mitt-control
```

## Bench sketches

The three sensor sketches cover steps 3–5 of the five-step bench order in
[`03-electrical.md §3.5.3`](../docs/build/03-electrical.md#353-build-the-circuit-twice-and-not-for-the-reason-it-sounds-like).
`dbw_relay_test`, `kbd_drive` and `ibus_check` isolate the relay, keyboard drive and RC i-BUS paths.

| Step | Environment | Proves |
|---|---|---|
| 1 | *(no code)* | 3.3 V on the rail. A meter, so a jumper fault cannot be blamed on software |
| 2 | *(no code)* | each Hall latch snaps 0 ↔ 3.3 V and **stays**. A meter and a magnet |
| 3 | `i2c_scan` | `0x36` answers on `Wire` and `0x4A`/`0x4B` (BNO085) on `Wire1` — one device per bus |
| 4 | `as5600_check` | air gap set by AGC, and **no wrap** over the full mechanical travel |
| 5 | `quad_count` | counts rise one way and fall the other — the first proof of the half-pitch offset |
| RC | `ibus_check` | `Serial3` (pin 15) i-BUS frames, CH5 MUX / CH6 mode thresholds and TX-off failsafe |
| Cal | `calibrate_vehicle` | guided AS5600 sweep, rollout (`encoderReverse` + `metersPerTick`), TX-off failsafe, optional polarity probe and ready-to-paste `VehicleConfig` snippet |

## Running one

[PlatformIO](https://platformio.org/), as [`04-firmware.md §4.2`](../docs/build/04-firmware.md#42-toolchain-setup)
specifies:

```bash
pip install --user platformio
cd firmware/bench
pio run -e i2c_scan     -t upload -t monitor      # step 3
pio run -e as5600_check -t upload -t monitor      # step 4
pio run -e quad_count   -t upload -t monitor      # step 5
pio run -e calibrate_vehicle -t upload -t monitor # guided calibration (press 'p' to emit JSON)
```

To automatically validate and apply the `MITT_CAL_JSON` output from `calibrate_vehicle` into
[`vehicle_config.hpp`](vehicle/src/vehicle_config.hpp) (with host C++ verification and `git diff`,
plus optional `--flash`):

```bash
python3 scripts/apply_vehicle_calibration.py --port /dev/ttyACM0          # review diff first
python3 scripts/apply_vehicle_calibration.py --port /dev/ttyACM0 --flash  # apply + upload
```

Each environment builds **exactly one** source file. There is no shared state between them, so
no sketch can mask another's fault — which is the same reason the five steps are separate steps.

## Pins come from one table and are not repeated here

[`04-firmware.md` § the pin assignment](../docs/build/04-firmware.md#the-pin-assignment-the-one-table-that-must-be-frozen-before-an-iron-is-hot)
is the only place pin numbers are decided. The sketches use `18/19` for I²C because the Teensy
4.1's `Wire` fixes them, and `0/1` for the encoder because that table chose them. **If you change
a pin, change it there first** — the bench layout and the soldered signal board both read from
that table, and if any of the three disagreed the bench would prove nothing about the board.

## Two numbers in this code that came from somewhere

Both are the kind that are easy to type wrong and impossible to notice:

- **AGC mid-scale is ≈ 64, not 128.** The AS5600's AGC spans `0–255` at 5 V but `0–128` at
  3.3 V, and the Teensy 4.1 is a 3.3 V part. Aiming at 128 on this board means closing the air
  gap until the magnet nearly touches and the sensor still reports *too weak*.
- **36 counts per revolution.** 18 alternating magnets are **9 electrical cycles**, and the
  Teensy's hardware decoder counts all four edges, so `9 × 4 = 36`. That is the figure the
  sizing table in [`01-bom-sourcing.md`](../docs/build/01-bom-sourcing.md) settled on when it
  chose 18 magnets over 12 or 24.

## Bench build history

Written 2026-11-07. The bench sketches are built in CI against the pinned `teensy@6.0.0` platform.

*Until 2026-11-07 this said "syntax-checked against stub headers; never compiled" — and nothing
in CI touched `firmware/` at all, so the statement was true and stayed true. A page that tells
thirteen students to flash something should know the something builds; the
[`firmware` job](https://github.com/jrkwon/mrider/blob/main/.github/workflows/workspace.yml) now
does, in minutes and with no hardware.*
