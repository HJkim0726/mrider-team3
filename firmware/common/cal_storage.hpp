#pragma once

#include "cal_math.hpp"
#include <cstdint>
#include <cstddef>
#include <cstring>

namespace mitt_cal {

constexpr uint32_t kCalMagic = 0x4D524341;
constexpr uint16_t kCalVersion = 1;

struct CalibrationRecord {
    uint32_t magic = kCalMagic;
    uint16_t version = kCalVersion;
    uint16_t vehicle = 3;

    uint16_t leftRaw = 0;
    uint16_t centerRaw = 0;
    uint16_t rightRaw = 0;

    // 0 = development data, not approved for actuation.
    uint16_t reserved = 0;

    float leftDeg = 0;
    float rightDeg = 0;

    uint32_t crc = 0;
};

inline uint32_t calibrationCrc(
    const uint8_t* data, size_t size) {

    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];

        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^
                ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }

    return ~crc;
}

inline void sealCalibration(CalibrationRecord& r) {
    r.crc = calibrationCrc(
        reinterpret_cast<const uint8_t*>(&r),
        offsetof(CalibrationRecord, crc));
}

inline bool validateCalibration(
    const CalibrationRecord& r,
    uint16_t expectedVehicle) {

    if (r.magic != kCalMagic ||
        r.version != kCalVersion ||
        r.vehicle != expectedVehicle ||
        r.reserved != 0) {
        return false;
    }

    const uint32_t expected = calibrationCrc(
        reinterpret_cast<const uint8_t*>(&r),
        offsetof(CalibrationRecord, crc));

    if (r.crc != expected) return false;

    return computeSteeringCal(
        r.leftRaw,
        r.centerRaw,
        r.rightRaw,
        r.leftDeg,
        r.rightDeg).ok;
}

inline CalibrationRecord developmentCalibration() {
    CalibrationRecord r{};

    r.vehicle = 3;
    r.leftRaw = 3477;
    r.centerRaw = 3618;
    r.rightRaw = 3758;
    r.leftDeg = 20.0f;
    r.rightDeg = 18.0f;

    sealCalibration(r);
    return r;
}

}  // namespace mitt_cal
