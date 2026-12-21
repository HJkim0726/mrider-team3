#include "control.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace mitt {
namespace {
constexpr uint32_t powerHoldUs = 1000000;
constexpr uint32_t centerTimeoutUs = 700000;
constexpr uint32_t stallTimeoutUs = 300000;
constexpr uint32_t speedWindowUs = 80000;
constexpr uint32_t speedZeroTimeoutUs = 400000;
constexpr uint32_t reversalDwellUs = 200000;
constexpr float centerTolerance = 0.01745f;
constexpr float stallMovement = 0.00873f;
constexpr float stickDeadband = 0.12f;
constexpr float stationarySpeed = 0.05f;
constexpr float oneTurnRad = 6.2831853f;

bool positive(float v) { return std::isfinite(v) && v > 0; }
bool nonnegative(float v) { return std::isfinite(v) && v >= 0; }
int sign(float v) { return (v > 0) - (v < 0); }
float clamp(float value, float limit) { return std::clamp(value, -limit, limit); }

bool validSteeringGeometry(const SteeringConfig &steering) {
    const float travel = std::abs(steering.radiansPerCount) *
                         (int(steering.highCount) - steering.lowCount);
    return steering.lowCount < steering.centerCount &&
           steering.centerCount < steering.highCount && steering.highCount <= 4095 &&
           positive(travel) && travel <= oneTurnRad;
}

bool validActuationConfig(const VehicleConfig &c) {
    const auto &steering = c.steering;
    const auto &drive = c.drive;
    return positive(std::abs(drive.metersPerTick)) &&
           positive(steering.kp) && nonnegative(steering.ki) && nonnegative(steering.kd) &&
           positive(drive.speedLimitMps) && drive.speedLimitMps <= 1.0f &&
           positive(drive.effortUsPerMps) && positive(drive.slewUsPerSecond) &&
           steering.maxEffortUs > 0 && steering.maxEffortUs <= 500 &&
           drive.maxEffortUs > 0 && drive.maxEffortUs <= 500 &&
           (steering.polarity == 1 || steering.polarity == -1) &&
           (drive.polarity == 1 || drive.polarity == -1) &&
           c.receiverFailsafeVerified;
}

float angleFromCount(const SteeringConfig &steering, uint16_t raw) {
    return (int(raw) - steering.centerCount) * steering.radiansPerCount;
}

int32_t tickDelta(int32_t current, int32_t previous) {
    const uint32_t wrapped = uint32_t(current) - uint32_t(previous);
    int32_t delta;
    std::memcpy(&delta, &wrapped, sizeof(delta));
    return delta;
}

float stick(float value) {
    if (std::abs(value) <= stickDeadband) return 0;
    return sign(value) * (std::abs(value) - stickDeadband) / (1 - stickDeadband);
}
} // namespace

Controller::Controller(VehicleConfig vehicle)
    : config(vehicle),
      steeringGeometryValid(validSteeringGeometry(vehicle.steering)),
      calibrated(steeringGeometryValid && validActuationConfig(vehicle)),
      leftLimit(std::max(-maxSteeringRad,
                         std::min(angleFromCount(config.steering, config.steering.lowCount),
                                  angleFromCount(config.steering, config.steering.highCount)))),
      rightLimit(std::min(maxSteeringRad,
                          std::max(angleFromCount(config.steering, config.steering.lowCount),
                                   angleFromCount(config.steering, config.steering.highCount)))) {}

void Controller::resetEffort() {
    integral = 0;
    throttle = 0;
    stallTracking = false;
}

void Controller::stop(bool center, uint32_t now) {
    if (mode != Mode::estop) {
        centering = center;
        centerStartedUs = now;
    } else if (!center) {
        centering = false;
    }
    mode = Mode::estop;
    armPrimed = false;
    manualSelected = false;
    resetEffort();
}

void Controller::measureSpeed(uint32_t nowUs, int32_t driveTicks) {
    if (!sampledSpeed) {
        sampledSpeed = true;
        previousTicks = driveTicks;
        speedSampleUs = stoppedAtUs = nowUs;
    }
    const uint32_t elapsed = nowUs - speedSampleUs;
    if (elapsed < speedWindowUs) return;
    const int32_t delta = tickDelta(driveTicks, previousTicks);
    if (delta != 0) {
        speed = delta * config.drive.metersPerTick * (1e6f / elapsed);
        speedSampleUs = nowUs;
        previousTicks = driveTicks;
        return;
    }
    if (elapsed >= speedZeroTimeoutUs) {
        speed = 0;
        speedSampleUs = nowUs;
        return;
    }
    // Cap reported speed by the 1-tick upper bound while waiting for the next low-speed tick.
    const float maxSpeed = std::abs(config.drive.metersPerTick) * (1e6f / elapsed);
    speed = clamp(speed, maxSpeed);
}

float Controller::steeringEffort(float target, float angle, float rate, float dt) {
    const float error = target - angle;
    if (std::abs(error) <= centerTolerance) {
        integral = 0;
        return 0;
    }
    const double limit = config.steering.maxEffortUs;
    const double nextIntegral = std::clamp(
        integral + double(config.steering.ki) * error * dt, -limit, limit);
    const double proportional = double(config.steering.kp) * error -
                                double(config.steering.kd) * rate;
    const double nextEffort = proportional + nextIntegral;
    if (std::abs(nextEffort) <= limit || (nextEffort > 0) != (error > 0)) {
        integral = static_cast<float>(nextIntegral);
    }
    const float effort = static_cast<float>(std::clamp(proportional + integral, -limit, limit));
    if ((angle <= leftLimit && effort < 0) || (angle >= rightLimit && effort > 0)) {
        integral = 0;
        return 0;
    }
    return effort;
}

float Controller::driveEffort(float target, uint32_t now, float dt) {
    const int requested = sign(target);
    const bool moving = std::abs(speed) > stationarySpeed;
    if (moving || throttle != 0) stoppedAtUs = now;

    // The reading moves in steps of one tick per speed window (vehicle 3: 1.8 cm in 80 ms,
    // 0.22 m/s), so a car at the limit reads up to one step above it. Cut at once only past
    // that step. Within it, ease toward the effort for one step below the limit (vehicle 3:
    // 105 us) and no lower: neutral brakes, and cutting at the limit itself stopped vehicle 3
    // every 0.5 s at full stick (2026-12-21).
    const float speedStep = std::abs(config.drive.metersPerTick) * (1e6f / speedWindowUs);
    const float excess = std::abs(speed) - config.drive.speedLimitMps;
    if (excess >= speedStep || (moving && requested && requested != sign(speed))) {
        throttle = 0;
        return 0;
    }

    float desired = clamp(target * config.drive.effortUsPerMps, config.drive.maxEffortUs);
    if (excess >= 0) {
        desired = clamp(desired, std::max(0.0f, config.drive.speedLimitMps - speedStep) *
                                     config.drive.effortUsPerMps);
    }
    if (requested && direction && direction != requested &&
        (throttle != 0 || now - stoppedAtUs < reversalDwellUs)) {
        desired = 0;
    }
    throttle += clamp(desired - throttle, config.drive.slewUsPerSecond * dt);
    if (throttle != 0) direction = sign(throttle);
    return throttle;
}

ControlResult Controller::step(const ControlInput &in) {
    ControlResult result;
    auto &feedback = result.feedback;
    auto &actuation = result.actuation;
    const auto &board = in.board;
    const auto &rc = board.rc;
    const auto &steering = config.steering;
    const auto &drive = config.drive;
    const uint32_t now = in.nowUs;
    const float dt = std::min<uint32_t>(now - lastStepUs, 2 * controlPeriodUs) * 1e-6f;
    lastStepUs = now;
    measureSpeed(now, board.driveTicks);
    feedback.driveTicks = board.driveTicks;
    feedback.wheelSpeedMps = positive(std::abs(drive.metersPerTick))
        ? speed : std::numeric_limits<float>::quiet_NaN();

    const float angle = angleFromCount(steering, board.rawAngle);
    const bool angleOk = board.angleValid && steeringGeometryValid && std::isfinite(angle) &&
                         board.rawAngle >= steering.lowCount && board.rawAngle <= steering.highCount;
    const float rate = angleOk && haveAngle && dt > 0 ? (angle - lastAngle) / dt : 0;
    feedback.steeringRad = angleOk ? angle : std::numeric_limits<float>::quiet_NaN();
    haveAngle = angleOk;
    lastAngle = angle;
    const bool angleIgnored = steering.angleAlwaysOk || steering.effortCommand;
    const bool steeringOk = angleIgnored || angleOk;

    if (board.senseLive && !senseWasLive) senseRaisedUs = now;
    senseWasLive = board.senseLive;
    powerReady = board.senseLive && (powerReady || now - senseRaisedUs >= powerHoldUs);
    const bool rcOk = rc.fresh && rc.mux != Mux::unknown && rc.mode != RcMode::unknown;
    const bool commandOk = in.command.valid && now - in.command.receivedUs <= commandTimeoutUs &&
                           std::isfinite(in.command.steeringRad) && std::isfinite(in.command.speedMps);
    const float rcSteer = stick(rc.steering);
    const float rcDrive = stick(rc.throttle);
    const bool sticksNeutral = rcSteer == 0 && rcDrive == 0;
    const bool rcKill = rc.mode == RcMode::kill;
    const RcMode previousRcMode = lastRcMode;
    lastRcMode = rc.mode;

    if (!board.senseLive) feedback.faults |= estopInput;
    if (!calibrated) feedback.faults |= calibrationMissing;
    if (!angleIgnored && (!board.angleValid || (calibrated && !angleOk))) {
        feedback.faults |= encoder;
    }
    if (!rcOk) feedback.faults |= rcLoss;
    if (!in.timingOk) feedback.faults |= controlTiming;
    if (mode != Mode::estop || centering || bypass) {
        latchedFaults |= feedback.faults & (encoder | rcLoss | controlTiming);
    }

    if (!powerReady || !rcOk || !in.timingOk || !calibrated || !steeringOk || rcKill) {
        bypass = false;
        stop(false, now);
        armPrimed = powerReady && rcOk && in.timingOk && calibrated && steeringOk && rcKill &&
                    rc.mux == Mux::master && sticksNeutral;
    } else if (rc.mux == Mux::slave) {
        // CH5 switches the hardware MUX. Preserve its DBW path only if it was armed.
        bypass = bypass || mode != Mode::estop;
        stop(false, now);
    } else {
        bypass = false;
        if (mode == Mode::estop && armPrimed && previousRcMode == RcMode::kill &&
            rc.mode == RcMode::manual && sticksNeutral) {
            mode = Mode::manual;
            manualSelected = true;
            centering = false;
            latchedFaults = 0;
            stalled = false;
        }
        armPrimed = false;

        if (mode != Mode::estop) {
            if (rc.mode == RcMode::manual || !sticksNeutral) {
                if (mode != Mode::manual) resetEffort();
                mode = Mode::manual;
                manualSelected = rc.mode == RcMode::manual;
            } else if (manualSelected && previousRcMode == RcMode::manual) {
                if (commandOk) {
                    mode = Mode::autonomous;
                    resetEffort();
                }
                manualSelected = false;
            }
            if (mode == Mode::autonomous && !commandOk) {
                latchedFaults |= staleCommand;
                stop(true, now);
            }
        }
    }

    // With effort commands there is no angle to center on: release the relay at once.
    if (centering && (steering.effortCommand || now - centerStartedUs >= centerTimeoutUs ||
                      std::abs(angle) <= centerTolerance || stalled)) {
        centering = false;
        resetEffort();
    }

    feedback.mode = mode;
    feedback.faults |= latchedFaults;
    actuation.relayEnabled = bypass || mode != Mode::estop || centering;
    if (!angleIgnored && angleOk && (angle <= leftLimit || angle >= rightLimit)) {
        feedback.faults |= atLimit;
    }
    if (bypass || (mode == Mode::estop && !centering)) {
        if (stalled) feedback.faults |= stall;
        return result;
    }

    float effort = 0;
    if (steering.effortCommand) {
        // The laptop closes the loop. Pass the demand straight to the motor driver.
        // The laptop's effort is left-positive like an angle, so polarity maps it onto
        // the driver below. The RC stick already is a driver command: the MUX's direct
        // path feeds it to the driver as is. Cancel the polarity for it, so manual
        // through the Teensy steers the same way as CH5 direct (vehicle 3, 2026-12-20:
        // with polarity -1 the stick steered backwards in manual only).
        feedback.steeringSetpointRad = std::numeric_limits<float>::quiet_NaN();
        effort = mode == Mode::autonomous
            ? std::clamp(in.command.steeringRad, -1.0f, 1.0f) * steering.maxEffortUs
            : rcSteer * steering.maxEffortUs * steering.polarity;
    } else {
        if (mode == Mode::manual) feedback.steeringSetpointRad = rcSteer * maxSteeringRad;
        if (mode == Mode::autonomous) feedback.steeringSetpointRad = in.command.steeringRad;
        feedback.steeringSetpointRad =
            std::clamp(feedback.steeringSetpointRad, leftLimit, rightLimit);
        effort = steeringEffort(feedback.steeringSetpointRad, angle, rate, dt);
    }
    if (angleIgnored) {
        stallTracking = false; // stall is judged from the angle, which is not trusted here
    } else if (stalled && sign(effort) == stallDirection) {
        effort = 0;
        integral = 0;
    } else if (effort != 0) {
        stalled = false;
        if (!stallTracking || sign(effort) != stallDirection ||
            std::abs(angle - stallAngle) >= stallMovement) {
            stallTracking = true;
            stallDirection = sign(effort);
            stallStartedUs = now;
            stallAngle = angle;
        } else if (now - stallStartedUs >= stallTimeoutUs) {
            stalled = true;
            effort = 0;
            integral = 0;
        }
    } else {
        stallTracking = false;
    }
    if (stalled) feedback.faults |= stall;
    actuation.steeringPulseUs += std::lround(effort) * steering.polarity;

    if (mode != Mode::estop && !stalled) {
        const float target = mode == Mode::manual ? rcDrive * drive.speedLimitMps :
                             clamp(in.command.speedMps, drive.speedLimitMps);
        actuation.drivePulseUs += std::lround(driveEffort(target, now, dt)) * drive.polarity;
    } else {
        throttle = 0;
    }
    return result;
}

} // namespace mitt
