#include "cal_math.hpp"

#include <cassert>
#include <cmath>

using namespace mitt_cal;

namespace {

void steeringCalDecreasingAndIncreasing() {
    // Left turn yields higher count than right turn (decreasing left -> right).
    const auto dec = computeSteeringCal(2300, 2000, 1700, 20.0f, 20.0f);
    assert(dec.ok);
    assert(dec.lowCount == 1700 && dec.centerCount == 2000 && dec.highCount == 2300);
    assert(dec.radiansPerCount > 0.0f);
    assert(std::abs((2300 - 2000) * dec.radiansPerCount - 20.0f * kDegToRad) < 1e-4f);
    assert(std::abs((1700 - 2000) * dec.radiansPerCount + 20.0f * kDegToRad) < 1e-4f);

    // Left turn yields lower count than right turn (increasing left -> right).
    const auto inc = computeSteeringCal(1700, 2000, 2300, 20.0f, 20.0f);
    assert(inc.ok);
    assert(inc.lowCount == 1700 && inc.centerCount == 2000 && inc.highCount == 2300);
    assert(inc.radiansPerCount < 0.0f);
    assert((1700 - 2000) * inc.radiansPerCount > 0.0f); // left turn is +rad
    assert((2300 - 2000) * inc.radiansPerCount < 0.0f); // right turn is -rad
}

void steeringCalRejectsWrapAndBadInput() {
    assert(!computeSteeringCal(100, 4050, 3900, 20.0f, 20.0f).ok);
    assert(!computeSteeringCal(2005, 2000, 1995, 20.0f, 20.0f).ok);
    assert(!computeSteeringCal(5000, 2000, 1700, 20.0f, 20.0f).ok);
    assert(!computeSteeringCal(2300, 2000, 1700, 0.0f, 20.0f).ok);
}

void repeatedSteeringCalibration() {
    const uint16_t left[3] = {3480, 3482, 3484};
    const uint16_t center[3] = {3610, 3612, 3614};
    const uint16_t right[3] = {3740, 3742, 3744};

    const auto result = computeRepeatedSteeringCal(
        left, center, right, 20.0f, 20.0f);

    assert(result.ok);
    assert(result.lowCount == 3482);
    assert(result.centerCount == 3612);
    assert(result.highCount == 3742);
    assert(result.radiansPerCount < 0.0f);

    const auto reverse = computeRepeatedSteeringCal(
        right, center, left, 20.0f, 20.0f);

    assert(reverse.ok);
    assert(reverse.radiansPerCount > 0.0f);

    const uint16_t unstable[3] = {3480, 3550, 3482};

    assert(!computeRepeatedSteeringCal(
        unstable, center, right, 20.0f, 20.0f).ok);

    const uint16_t invalid[3] = {5000, 5000, 5000};

    assert(!computeRepeatedSteeringCal(
        invalid, center, right, 20.0f, 20.0f).ok);

    assert(!computeRepeatedSteeringCal(
        left, center, right, 0.0f, 20.0f).ok);

    assert(!computeRepeatedSteeringCal(
        center, left, right, 20.0f, 20.0f).ok);
}

void rolloutCalDetectsReverseAndScale() {
    // Vehicle 3: pushing 5.0 m forward produces -294 raw ticks (~0.017007 m/tick).
    const auto rev = computeRolloutCal(-294, 5.0f);
    assert(rev.ok);
    assert(rev.encoderReverse);
    assert(std::abs(rev.metersPerTick - (5.0f / 294.0f)) < 1e-6f);

    const auto fwd = computeRolloutCal(294, 5.0f);
    assert(fwd.ok);
    assert(!fwd.encoderReverse);
    assert(std::abs(fwd.metersPerTick - (5.0f / 294.0f)) < 1e-6f);

    assert(!computeRolloutCal(5, 5.0f).ok);
    assert(!computeRolloutCal(100, 0.05f).ok);
}

void receiverFailsafeRules() {
    assert(evaluateReceiverFailsafe(true, 1500, 1500, 2000).ok);
    assert(evaluateReceiverFailsafe(false, 1500, 1500, 1000).ok);
    assert(!evaluateReceiverFailsafe(false, 1500, 1500, 1500).ok);
    assert(!evaluateReceiverFailsafe(false, 1800, 1500, 1000).ok);
    assert(!evaluateReceiverFailsafe(false, 1500, 1300, 1000).ok);
}

void polarityAndEffortHelpers() {
    assert(computeSteeringPolarity(+50, +0.001f) == 1);
    assert(computeSteeringPolarity(+50, -0.001f) == -1);
    assert(computeSteeringPolarity(-50, -0.001f) == 1);
    assert(computeSteeringPolarity(+2, +0.001f) == 0);

    assert(computeDrivePolarity(+10) == 1);
    assert(computeDrivePolarity(-10) == -1);
    assert(computeDrivePolarity(+1) == 0);

    assert(std::abs(computeEffortUsPerMps(120, 0.6f) - 200.0f) < 1e-4f);
    assert(computeEffortUsPerMps(120, 0.01f) == 0.0f);
}

}  // namespace

int main() {
    repeatedSteeringCalibration();
    steeringCalDecreasingAndIncreasing();
    steeringCalRejectsWrapAndBadInput();
    rolloutCalDetectsReverseAndScale();
    receiverFailsafeRules();
    polarityAndEffortHelpers();
}
