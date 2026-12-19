#include "cal_storage.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace mitt_cal;

int main() {
    auto original = developmentCalibration();

    assert(validateCalibration(original, 3));
    std::puts("PASS: development calibration");

    uint8_t storage[sizeof(CalibrationRecord)]{};

    std::memcpy(storage, &original, sizeof(original));

    CalibrationRecord restored{};
    std::memcpy(&restored, storage, sizeof(restored));

    assert(validateCalibration(restored, 3));
    assert(restored.centerRaw == 3618);
    std::puts("PASS: save and restore");

    auto result = computeSteeringCal(
        restored.leftRaw,
        restored.centerRaw,
        restored.rightRaw,
        restored.leftDeg,
        restored.rightDeg);

    assert(result.ok);

    std::printf(
        "low=%u center=%u high=%u rad/count=%.7f\n",
        result.lowCount,
        result.centerCount,
        result.highCount,
        result.radiansPerCount);

    restored.centerRaw++;
    assert(!validateCalibration(restored, 3));
    std::puts("PASS: corrupted data rejection");

    restored = original;
    restored.version++;
    sealCalibration(restored);
    assert(!validateCalibration(restored, 3));
    std::puts("PASS: version rejection");

    assert(!validateCalibration(original, 2));
    std::puts("PASS: vehicle mismatch rejection");

    restored = original;
    restored.centerRaw = 5000;
    sealCalibration(restored);
    assert(!validateCalibration(restored, 3));
    std::puts("PASS: invalid geometry rejection");

    std::memset(storage, 0xFF, sizeof(storage));
    std::memcpy(&restored, storage, sizeof(restored));
    assert(!validateCalibration(restored, 3));
    std::puts("PASS: empty storage rejection");

    std::puts("ALL CALIBRATION STORAGE TESTS PASSED");
}
