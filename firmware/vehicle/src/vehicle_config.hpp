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

    // Initial PID candidates.
    cfg.steering.kp = 350.0f;
    cfg.steering.ki = 0.0f;
    cfg.steering.kd = 15.0f;
    cfg.steering.maxEffortUs = 180;
    cfg.steering.polarity = -1;

    // Measured drive encoder: 5 m / 279 ticks.
    cfg.drive.encoderReverse = true;
    cfg.drive.metersPerTick = 5.0f / 279.0f;

    cfg.drive.speedLimitMps = 0.6f;
    cfg.drive.effortUsPerMps = 200.0f;
    cfg.drive.slewUsPerSecond = 400.0f;
    cfg.drive.maxEffortUs = 180;
    cfg.drive.polarity = 1;

    cfg.receiverFailsafeVerified = false;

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
