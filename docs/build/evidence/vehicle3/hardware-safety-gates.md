# Vehicle 3 — Hardware and safety gate records

Code baseline: `19da4bc96582aff529afd01e36fd2994be820e6c`; report snapshot: `2e1e0444c2e414807d7fd713b5e28a1b00f3a892` (report-only addition). Test references: final presentation and dated bench records.

Requirements: [DBW numeric contract](../../../design/dbw.md#12-numeric-interface-contract), [safety protocol](../../../design/safety.md), [bench record sheets](../../06-bench-test.md), [manual-drive records](../../07-manual-drive.md), [mechanical records](../../02-mechanical.md).

| Item | Target | Actual result / conditions | Assessment |
|---|---|---|---|
| Steering steady state | ≤1° | No measured tracking error; AS5600 replaced with camera feedback | Not measured |
| Steering RMS | ≤1.5° over ±20° | No independent sweep result | Not measured |
| Steering step | 10° to 90% ≤400 ms | No time-series step test | Not measured |
| Overshoot | ≤15% | No step trace | Not measured |
| Steering loop rate | ≥200 Hz on Teensy | Host loop configured 50 Hz; Teensy 200 Hz setting is not measured steering position-loop rate | Design deviation; original criterion not demonstrated |
| Actuation frame rate | Measure and pin | No measurement recorded | Not measured |
| Command stream | ≥50 Hz | No sustained rate measurement recorded | Not measured |
| RC override | ≤200 ms | Qualitative switching reported; no timing | Partial verification |
| E-stop traction cut | ≤200 ms, 10/10 trials, laptop off | Qualitative demonstration reported; timing and laptop-off conditions not confirmed | Partial verification |
| Steering range | ±22.5° road-wheel | One-lock record inner 20°, outer 15°/18°; both locks unmeasured | Incomplete |
| Drift | ≤0.5° over 30 min | No hold trace | Not measured |
| Backlash / hysteresis | Record both approach directions | No paired angle measurements | Not measured |
| Disturbance rejection | Return to setpoint | No response trace | Not measured |
| Command loss | >500 ms: ESTOP, zero throttle, centered then de-energized | Timeout code; physical behavior unmeasured | Not verified |
| Both override layers | A and B including halted Teensy | Relay switching is reported; separate halted-Teensy Layer B test not documented | Not verified |
| Encoder calibration | Verify fitted encoder | 36 counts/rev design; two manual 5 m rollouts −279 counts each; 0.017921 m/count | Calibration reported; raw logs missing |
| IMU publication | ≥100 Hz | 100.2 Hz over 8 s, 19 Dec | Short check meets rate target |
| V1 steering stall current | Measure | Worksheet blank per PPT slide 37 | Not measured |
| V2 sensor shaft travel | Measure | Partial shaft-related record in report; quantitative lock-to-lock travel unavailable | Not measured |
| V3 shaft diameter | Measure | Worksheet blank per PPT slide 37 | Not measured |

Unmeasured items lack qualifying test records; trial counts, spread and specific reasons are unrecorded unless stated. The steering architecture was changed following AS5600 measurement failure. PPT slide 20 reports steering angle overestimate ~1.45× and wheel-odometry rotation overestimate 30–38%; raw data and independent reference are missing. These values describe estimation error rather than steering tracking error.

## IMU and calibration results

[IMU record](2026-12-19-imu-check.md) and [raw CCW log](2026-12-19-imu-ccw-rotation.log): one documented hand-rotation test, stationary yaw 87.6–87.7°, gyro z −0.012 to +0.008 rad/s; yaw change 193.0°, integrated gyro 191.3°. Absolute reference rotation not measured; clockwise, 90°, 360° and 60 s stationary tests unrecorded. The firmware revision and local changes are recorded in the IMU test record.

## Failsafe matrix — physical test results

| Row | Scenario | Test result / limitation |
|---|---|---|
| 1 | Command loss | No timed physical stop record |
| 2 | USB loss | No deliberate loss/recovery record; see software gates |
| 3 | RC loss | No deliberate loss/recovery record |
| 4 | Brownout | No measured logic-rail/stall test |
| 5 | E-stop | Qualitative demonstration; timing, laptop-off and coast-down not documented |
| 5a | E-stop release / restart | Neutral output and safe restart not tested in recorded trials |
| 6 | Actuation signal loss | No physical timeout record |
| 7 | Steering jam | StallGuard implementation reported; physical test not established |
| 8 | Firmware hang | No deliberate hang/watchdog physical record |
| 9 | Angle sensor fault | AS5600 failure and camera timeout implementation reported; physical safe-state test not established |

Firmware logic tests cover software behavior; physical failsafe acceptance remains incomplete.

## Bring-up ladder

| Stage | Required scope | Test status |
|---|---|---|
| 0 | Teensy/sensor/USB without motors | Partial short topic-rate evidence; 30 min USB missing |
| 1 | Steering bench loop, limits, stall and signal loss | AS5600 failure; replacement loop performance not established |
| 2 | Both channels and both override layers | Qualitative evidence only; Layer B not established |
| 3 | Relay MUX, E-stop and full failsafe matrix | Partial demonstration; full matrix and laptop-off test missing |
| 4 | Vehicle on stands, repeat safety matrix | Real launch snapshot on stands, no driving; full safety matrix and brownout test missing |
| 5 | Ground manual DBW, E-stop under motion, thermal/backlash gate | Ground RC/SLAM/Nav2 runs reported; no signed stage/date, three coast-down trials or thermal/backlash record |

Highest consecutively passed stage and date: **not recorded**. Ground demonstration requires completion of the official safety protocol and instructor/team confirmation.
