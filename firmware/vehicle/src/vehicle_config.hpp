#pragma once

#include "control.hpp"

namespace mitt {

// Populate from the measured lock-to-lock sweep, rollout and current-limited
// tuning for each car. A blank profile can publish telemetry but cannot arm.
// BEGIN vehicle1
constexpr VehicleConfig vehicle1{};
// END vehicle1

// BEGIN vehicle2
constexpr VehicleConfig vehicle2{};
// END vehicle2

// BEGIN vehicle3
constexpr VehicleConfig vehicle3 = []() {
    VehicleConfig cfg{};

    // Provisional steering geometry.
    // Not approved for physical actuation.
    cfg.steering.lowCount = 3477;
    cfg.steering.centerCount = 3618;
    cfg.steering.highCount = 3758;
    cfg.steering.radiansPerCount = -0.0023602f;
    // The AS5600 is not trusted (2026-12-19 sweep: left 3460, center 3556, right 3524).
    // Steering is judged on the laptop instead; the Teensy reports it as always healthy.
    cfg.steering.angleAlwaysOk = true;
    // The laptop runs the steering PID on the ArUco marker angle and sends effort, -1..1 of
    // maxEffortUs (ros2_ws/src/mitt_control/scripts/marker_steering.py). The PID gains below
    // are unused in this mode but still validated.
    cfg.steering.effortCommand = true;

    // Initial PID candidates.
    cfg.steering.kp = 350.0f;
    cfg.steering.ki = 0.0f;
    cfg.steering.kd = 15.0f;
    cfg.steering.maxEffortUs = 180;
    cfg.steering.polarity = -1;

    // Measured drive encoder: 5 m / 279 ticks.
    cfg.drive.encoderReverse = true;
    cfg.drive.metersPerTick = 5.0f / 279.0f;

    // The speed reads in 0.22 m/s steps (one tick per 80 ms window): 0.45, 0.67, 0.90.
    // A 0.6 limit sat between 0.45 and 0.67, so the limiter acted from 0.42 m/s and the
    // car surged at full stick. At 0.75 only a 0.90 reading (over 0.63 m/s) reaches it,
    // and full stick is capped at 110 us (about 0.55 m/s) to stay below that. The effort
    // per m/s stays 200 so slow commands still start the car (2026-12-21).
    cfg.drive.speedLimitMps = 0.75f;
    cfg.drive.effortUsPerMps = 200.0f;
    cfg.drive.slewUsPerSecond = 400.0f;
    cfg.drive.maxEffortUs = 110;
    cfg.drive.polarity = 1;

    cfg.receiverFailsafeVerified = true;

    return cfg;
}();
// END vehicle3

// BEGIN vehicle88
constexpr VehicleConfig vehicle88{};
// END vehicle88

constexpr VehicleConfig configFor(int vehicle) {
    switch (vehicle) {
        case 1: return vehicle1;
        case 2: return vehicle2;
        case 3: return vehicle3;
        case 88: return vehicle88;
        default: return {};
    }
}

constexpr int vehicleNumber = MITT_VEHICLE;
static_assert(vehicleNumber == 1 || vehicleNumber == 2 || vehicleNumber == 3 ||
              vehicleNumber == 88, "Select a supported vehicle");
constexpr int rosDomain = 10 + vehicleNumber;
constexpr VehicleConfig vehicleConfig = configFor(vehicleNumber);

} // namespace mitt
