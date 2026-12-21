# Vehicle 3 — Software acceptance gate records

Code baseline: `c7949ccc933099cf1f62d55409f804dc9752c00d`; report snapshot: `d1cc7c2a8095f5675372f9e063d2fd7ec9d3549c` (report-only addition). Test references: final presentation (2026-12-21), earlier experiment summary and dated execution records.

Commit hashes were rewritten on 2026-12-21 to fix the author only; file trees are identical: 19da4bc → c7949cc, 2e1e044 → d1cc7c2, 9d044a7 → 67b2868. The raw gate 5 records in gate5_launch_parity/ keep the old 9d044a7.

Requirements: [software §8](../../../design/software.md#8-semester-1-scope-and-software-acceptance-gates), [final demo §6](../../../course/announcements/2026-12-21-final-demo.md), [report skeleton](../../../course/final-report.md). Gate numbering follows the final report.

| # | Gate / target | Measured result | Assessment | Trials / spread |
|---|---|---|---|---|
| 1 | Clean build/test; non-linter tests; headless teleop | Geometry 24 pass / 1 skip; bridge 5 pass; CI build and functional tests reported passing; 62 linter failures reported; scripted teleop 4/4 checks | Partial; clean full test not established | One teleop run, four checks; full build/test trial count unknown |
| 2 | Status sustained ≥50 Hz | 60.0 Hz in 8 s check; bag averages 42.8–60.0 Hz reported | Below target in evening Nav2 bag | One documented 8 s check; bag count and within-run spread unknown |
| 3 | Zero USB session dropouts over ≥30 min | No dedicated 30 min test; 8 gaps >250 ms (about 0.9–14 s) in earlier analysis | Not measured | No qualifying trial |
| 4 | F710 to wheel motion p95 ≤100 ms | No measurement | Not measured | No documented trial |
| 5 | Identical teleop launch; plugin only | 8/8 snapshot comparisons pass | Conditional; real teleop excluded | One snapshot per side; not eight independent trials |
| 6 | Twin range, rate limit, wheelbase, command latency within 10% | Wheelbase 0%; inner angle +9.5%, outer +12% (15°) / −6.7% (18° YAML); rate and latency unmeasured | Below target / incomplete | Turning runs reported left/right; repeat count and spread unknown |
| 7 | 20 m straight drift ≤2% | No 20 m result; 5 m calibration twice, −279 counts each | Not measured | Two calibration runs, count range −279 to −279; no qualifying trial |
| 8 | Closed 20 m figure-8 heading error ≤5° | No measurement | Not measured | No documented trial |
| 9 | Closed ≥30 m SLAM loop; wall discrepancy ≤10 cm; unedited map loads in Nav2 | 54.5 m in 424 s; endpoint 18.3 m from start; wall discrepancy 2–47 cm reported | Below target; map load provenance incomplete | One reported mapping run; wall sample count unknown |

## 1. Build and test

- Procedure/conditions: CI and functional tests reported in PPT slide 36; exact full-suite command, run ID and test log not recorded. Headless Gazebo on ROS Humble, commit `67b2868`, vehicle 3, simulated joystick inputs, four phases of 2/3/3/3 s.
- Evidence: [sim summary](gate5_launch_parity/20261221-005244_sim/summary.md), [environment](gate5_launch_parity/20261221-005244_sim/env.txt), [raw scripted check](gate5_launch_parity/20261221-005244_sim/drive_check.json), [CI definition](../../../../.github/workflows/workspace.yml).
- Measured phases: deadman released ~0 m; forward 1.495 m; forward/left 1.431 m displacement and 55.78° turn; deadman release 0.005 m displacement and final speed ~0 m/s. Four checks pass in one run. Physical F710 latency and full-suite acceptance remain separate test items.
- Record limitations: full build/test output, CI run link, linter failure details and final snapshot rerun.

## 2. DBW status rate

- Procedure/conditions: 19 Dec, vehicle 3, serial micro-ROS at 115200, domain 13; 8 s topic-rate check. Recorded 60.0 Hz. PPT slide 36 reports bag averages 42.8–60.0 Hz, evening Nav2 42.8 Hz. These are averages across recordings, not instantaneous min/max or standard deviation.
- Evidence: [IMU and DBW check](2026-12-19-imu-check.md). Raw bag paths, exact rate calculation and firmware revision for later runs are not available in the repository.
- Outcome: sustained ≥50 Hz not established; reported evening average below target. Cause not confirmed.

## 3. USB stability

- Not measured, because no dedicated continuous ≥30 min USB session test is documented (PPT slide 36). 
- The earlier experiment summary records eight gaps >250 ms (about 0.9–14 s); final presentation slides 36 and 41 report gaps and zero DBW disconnects respectively. Definitions and analysis intervals may differ. Status-message gaps and USB session dropouts are distinct metrics; the 30 min session test remains incomplete.
- Record limitations: timestamped agent/USB logs, session duration, dropout definition and raw bag location.

## 4. F710 latency

- Not measured; no end-to-end input-to-physical-wheel timing trial is documented (PPT slide 36). The earlier bag omitted `/joy` and DBW command topics. 
- Required procedure: synchronized input and wheel-motion timestamps, repeated trials, p95 and spread; no actual procedure or conditions recorded. The simulation teleop test covers a separate functional requirement.

## 5. Same launch / ADR-SW4

- Procedure/conditions: one headless sim snapshot and one real snapshot on 21 Dec, commit `67b2868`, ROS Humble. Real vehicle on stands, no driving; D455/ArUco launched separately. Compare controllers, interfaces, components, parameters, config, URDF and node sets.
- Evidence: [sim summary](gate5_launch_parity/20261221-005244_sim/summary.md), [real summary](gate5_launch_parity/20261221-005406_real/summary.md), [comparison](gate5_launch_parity/20261221-005406_real/compare.json), [real environment](gate5_launch_parity/20261221-005406_real/env.txt).
- Eight checks pass; 28 controller parameters match after documented exclusions; URDF outside hardware/Gazebo blocks matches. Real-only camera, marker controller and drivers are classified as below-plugin by the team. The gate is conditionally satisfied because the real configuration uses separate launches and excludes real teleop.

## 6. Twin against vehicle

- PPT slides 26, 29, 36: wheelbase 0.535 m in measured configuration and model (0% configuration difference). At equivalent steering input 19°, calculated/sim inner 21.9° vs measured 20° (+9.5%); outer 16.8° vs 15° (+12%). Empty world, 0.5 m/s, circle fit to rear-axle Gazebo ground truth. Sim radius 1.561 m vs recorded real radius 1.955 m (−20.2%); real radius requires remeasurement. Turning radius is a supplementary comparison metric.
- Steering rate limit and command latency: not measured; no paired tests documented, specific reason unknown. Full lock-to-lock range not established by this comparison. The vehicle YAML records outer 18° instead of 15°; against 18° the difference is −6.7%. Remeasurement is needed.
- Raw trajectories, wheel-angle measurements, repeat counts and uncertainty not recorded. The presentation is the source for the turning results. Physical dynamic agreement remains unverified.

## 7. Straight odometry

- Not measured, because only 5 m calibration is documented rather than an independent 20 m validation (PPT slides 21, 36). Two manual forward rollouts, −279 counts each; coefficient 5/279 = 0.017921 m/count, sign reversed for forward motion. Firmware configuration: [vehicle_config.hpp](../../../../firmware/vehicle/src/vehicle_config.hpp).
- Independent drift validation remains incomplete. Raw count logs and measurement uncertainty unavailable. The 42.5 m simulation result (+0.46%, slide 32) is a separate test.

## 8. Figure-8 odometry

- Not measured; no qualifying closed 20 m figure-8 trial or independent heading reference documented (PPT slide 36). Specific reason unknown. No raw data, trial conditions or spread available.

## 9. SLAM loop and map load

- PPT slides 36, 39: manual RC mapping in basement corridor/end room, 54.5 m in 424 s; endpoint 18.3 m from start, so not a closed loop. Reported wall discrepancy 2–47 cm exceeds 10 cm at the upper end. Moving mean speed 0.19 m/s, max 0.37 m/s; map 27.3 × 11.55 m at 0.05 m resolution.
- Evidence: [map directory](../../../../ros2_ws/src/mitt_navigation/maps/); PPT slides 39–41 report use of a map for Nav2. Exact map filename, unedited provenance, initial pose, raw bag and wall-comparison method were not recorded. Lobby demo zone and placement were not recorded.
- Supplementary stretch result: five Nav2 goals, reported AMCL final position errors 0.43, 0.28, 0.50, 0.28, 0.51 m (range 0.28–0.51 m); goal 4 included manual RC intervention. Goal reference was `/plan` endpoint, not independent ground truth. The result measures position attainment, including RC intervention; full autonomous success and SLAM gate compliance remain unverified.

## Additional driving results

- Approximate hallway World: 42.5 m in 108 s, no collision, minimum clearance 0.30 m; wheel odometry 42.7 m (+0.46% reported), endpoint error 0.72 m and +2.1°. World source and trajectory are not in the baseline repository.
- Nav2 goal times: 19.4, 17.6, 27.0, 68.2, 84.5 s; goal 4 includes RC intervention. Earlier summary reported 0/5; analysis equivalence is unresolved.
- [Earlier experiment summary](../../../course/remaining_gates.md) and [final report](../../../course/reports/vehicle3.md).

## Mapping and navigation analysis

| Map | Observed distortion | Maximum map→odom yaw correction |
|---|---|---:|
| basement5 | Duplicate corridor wall ~60 cm | 8.4° |
| basement6 | Wall rotation 10–12° | 22.6° |
| basement7 | Duplicate corridor rotated 15–16° | 26.2° |
| basement9 | Straighter corridor; end-room wall duplication 24–30 cm | 0° |

Presentation slides 47–48: distance_variance_penalty 0.5→0.1, angle_variance_penalty 1.0→0.01, minimum_angle_penalty 0.9→0.3, minimum_distance_penalty 0.5→0.3. The observed yaw correction is not an absolute heading accuracy measurement. [SLAM configuration](../../../../ros2_ws/src/mitt_navigation/config/slam_toolbox.yaml).

Mapping segment distances (17.5 + 38.6 = 56.1 m) differ from the reported total 54.5 m; the total is retained pending clarification of aggregation. Nav2 goal 5 heading −31° is reported; full heading errors and action results are unavailable. Mode totals: AUTO 359.5 s, RC 38.7 s, ESTOP 43.5 s, 14 transitions; zero DBW disconnects and localization resets in the final analysis.
