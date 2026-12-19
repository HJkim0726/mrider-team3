// Copyright 2026 MITT / MRider Team 3
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Pure C++17 calibration calculation and validation helpers shared by
// firmware/bench/src/calibrate_vehicle.cpp and host regression tests.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mitt_cal {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
constexpr uint16_t kAs5600MaxCount = 4095;
constexpr uint16_t kRcKillMaxUs = 1200;
constexpr uint16_t kRcNeutralUs = 1500;
constexpr uint16_t kRcNeutralTolUs = 60;

struct SteeringCalResult {
    bool ok = false;
    uint16_t lowCount = 0;
    uint16_t centerCount = 0;
    uint16_t highCount = 0;
    float radiansPerCount = 0.0f;
    const char * error = nullptr;
};

struct RolloutCalResult {
    bool ok = false;
    bool encoderReverse = false;
    float metersPerTick = 0.0f;
    const char * error = nullptr;
};

struct FailsafeCheckResult {
    bool ok = false;
    const char * reason = nullptr;
};

inline SteeringCalResult computeSteeringCal(
    uint16_t leftRaw,
    uint16_t centerRaw,
    uint16_t rightRaw,
    float leftDeg,
    float rightDeg) {
    SteeringCalResult out;
    if (leftRaw > kAs5600MaxCount || centerRaw > kAs5600MaxCount || rightRaw > kAs5600MaxCount) {
        out.error = "AS5600 raw count out of 12-bit range (0..4095)";
        return out;
    }
    if (!std::isfinite(leftDeg) || !std::isfinite(rightDeg) ||
        leftDeg <= 0.0f || leftDeg > 45.0f || rightDeg <= 0.0f || rightDeg > 45.0f) {
        out.error = "Measured lock angle must be in (0, 45] deg";
        return out;
    }

    const bool increasing = (leftRaw < centerRaw && centerRaw < rightRaw);
    const bool decreasing = (rightRaw < centerRaw && centerRaw < leftRaw);
    if (!increasing && !decreasing) {
        out.error = "AS5600 wrapped across 0/4095 or is non-monotonic; remount magnet/sensor";
        return out;
    }

    const int span = static_cast<int>(leftRaw) - static_cast<int>(rightRaw);
    if (std::abs(span) < 40) {
        out.error = "Steering count span too small (<40 counts); check magnet coupling";
        return out;
    }

    const float totalRad = (leftDeg + rightDeg) * kDegToRad;
    out.lowCount = std::min(leftRaw, rightRaw);
    out.centerCount = centerRaw;
    out.highCount = std::max(leftRaw, rightRaw);
    // Positive radians = left turn (REP-103 +Z).
    out.radiansPerCount = totalRad / static_cast<float>(span);
    out.ok = true;
    return out;
}

// Repeated steering calibration using three samples per position.
inline SteeringCalResult computeRepeatedSteeringCal(
    const uint16_t (&left)[3],
    const uint16_t (&center)[3],
    const uint16_t (&right)[3],
    float leftDeg,
    float rightDeg,
    uint16_t maxSpread = 10) {

    const auto stable = [maxSpread](const uint16_t (&v)[3]) {
        for (unsigned i = 0; i < 3; ++i) {
            if (v[i] > kAs5600MaxCount) return false;
        }

        const auto bounds = std::minmax_element(v, v + 3);
        return (*bounds.second - *bounds.first) <= maxSpread;
    };

    if (!stable(left) || !stable(center) || !stable(right)) {
        SteeringCalResult out;
        out.error = "Steering samples invalid or not repeatable";
        return out;
    }

    const auto average = [](const uint16_t (&v)[3]) {
        return static_cast<uint16_t>(
            (static_cast<uint32_t>(v[0]) + v[1] + v[2] + 1) / 3);
    };

    for (unsigned i = 0; i < 3; ++i) {
        if (!computeSteeringCal(
                left[i], center[i], right[i],
                leftDeg, rightDeg).ok) {
            SteeringCalResult out;
            out.error = "Invalid steering sweep";
            return out;
        }
    }

    return computeSteeringCal(
        average(left),
        average(center),
        average(right),
        leftDeg,
        rightDeg);
}

inline RolloutCalResult computeRolloutCal(int32_t rawDeltaTicks, float distanceMeters) {
    RolloutCalResult out;
    if (!std::isfinite(distanceMeters) || distanceMeters <= 0.1f) {
        out.error = "Rollout distance must be > 0.1 m";
        return out;
    }
    const int64_t absTicks = std::abs(static_cast<int64_t>(rawDeltaTicks));
    if (absTicks < 10) {
        out.error = "Too few encoder ticks (<10); check Hall latches and push farther";
        return out;
    }
    out.encoderReverse = (rawDeltaTicks < 0);
    out.metersPerTick = distanceMeters / static_cast<float>(absTicks);
    out.ok = true;
    return out;
}

inline FailsafeCheckResult evaluateReceiverFailsafe(
    bool timedOut, uint16_t ch1Us, uint16_t ch2Us, uint16_t ch6Us) {
    if (timedOut) {
        return {true, "PASS: i-BUS frames stopped on TX off (firmware triggers FAULT_RC_LOSS -> ESTOP)"};
    }
    const bool ch6Kill = (ch6Us <= kRcKillMaxUs);
    const bool ch1Neutral = (std::abs(static_cast<int>(ch1Us) - kRcNeutralUs) <= kRcNeutralTolUs);
    const bool ch2Neutral = (std::abs(static_cast<int>(ch2Us) - kRcNeutralUs) <= kRcNeutralTolUs);
    if (ch6Kill && ch1Neutral && ch2Neutral) {
        return {true, "PASS: TX off outputs CH6 KILL (<=1200 us) with neutral sticks"};
    }
    return {false, "FAIL: TX off still sends non-KILL CH6 or off-center sticks; configure TX failsafe"};
}

inline int computeSteeringPolarity(int32_t rawDeltaOnPositivePulse, float radiansPerCount) {
    if (std::abs(rawDeltaOnPositivePulse) < 5 || !std::isfinite(radiansPerCount) ||
        radiansPerCount == 0.0f) {
        return 0;
    }
    const float angleDelta = static_cast<float>(rawDeltaOnPositivePulse) * radiansPerCount;
    return angleDelta > 0.0f ? 1 : -1;
}

inline int computeDrivePolarity(int32_t forwardSignedTicksOnPositivePulse) {
    if (forwardSignedTicksOnPositivePulse >= 3) return 1;
    if (forwardSignedTicksOnPositivePulse <= -3) return -1;
    return 0;
}

inline float computeEffortUsPerMps(int pulseDeltaUs, float measuredSpeedMps) {
    if (pulseDeltaUs <= 0 || !std::isfinite(measuredSpeedMps) ||
        std::abs(measuredSpeedMps) < 0.05f) {
        return 0.0f;
    }
    return static_cast<float>(pulseDeltaUs) / std::abs(measuredSpeedMps);
}

}  // namespace mitt_cal
