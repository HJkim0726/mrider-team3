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
    // Measured 2026-11-29 (firmware/bench/src/kbd_drive.cpp): forward drive decreases raw QDC count.
    cfg.drive.encoderReverse = true;
    // Measured rollout: 5 m / 279 ticks, repeated twice.
    cfg.drive.metersPerTick = 5.0f / 279.0f;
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
