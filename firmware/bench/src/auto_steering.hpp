#pragma once

#include "cal_storage.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mitt_cal {

enum class SweepState {
    Idle,
    Left,
    Center,
    Right,
    ReturnCenter,
    Done,
    Fault
};

struct SweepInput {
    uint32_t nowMs = 0;
    uint16_t raw = 0;

    bool sensorValid = false;
    bool rcFresh = false;
    bool senseLive = false;
    bool master = false;
    bool autoEnabled = false;
    bool throttleNeutral = false;
};

struct SweepOutput {
    int simulatedPulseUs = 1500;
    uint16_t targetRaw = 0;
    SweepState state = SweepState::Idle;
    const char* fault = nullptr;

    // Simulation must never enable real actuators.
    bool relayEnabled = false;
};

class AutoSteering {
public:
    bool start(const CalibrationRecord& record,
               uint32_t nowMs) {

        if (active()) return false;

        if (!validateCalibration(record, 3)) {
            fail("Invalid calibration");
            return false;
        }

        record_ = record;
        cycle_ = 0;
        stable_ = false;
        fault_ = nullptr;
        phaseStarted_ = nowMs;
        state_ = SweepState::Left;

        return true;
    }

    void abort() {
        fail("Operator abort");
    }

    SweepOutput update(const SweepInput& in) {
        SweepOutput out{};

        out.state = state_;
        out.fault = fault_;

        if (!active()) return out;

        if (!in.sensorValid)
            return stop("Sensor invalid");

        if (!in.rcFresh)
            return stop("RC signal lost");

        if (!in.senseLive)
            return stop("E-stop active");

        if (!in.master)
            return stop("MUX not MASTER");

        if (!in.autoEnabled)
            return stop("AUTO disabled");

        if (!in.throttleNeutral)
            return stop("Throttle not neutral");

        const int low = std::min(
            record_.leftRaw, record_.rightRaw);

        const int high = std::max(
            record_.leftRaw, record_.rightRaw);

        if (in.raw < low || in.raw > high)
            return stop("Steering range exceeded");

        if (in.nowMs - phaseStarted_ >= 8000)
            return stop("Position timeout");

        // Stay inside the provisional endpoints.
        constexpr int margin = 15;

        const int leftTarget =
            record_.leftRaw < record_.rightRaw
                ? low + margin : high - margin;

        const int rightTarget =
            record_.rightRaw > record_.leftRaw
                ? high - margin : low + margin;

        int target = record_.centerRaw;

        switch (state_) {
            case SweepState::Left:
                target = leftTarget;
                break;

            case SweepState::Right:
                target = rightTarget;
                break;

            default:
                break;
        }

        out.targetRaw = target;

        const int error =
            target - static_cast<int>(in.raw);

        if (std::abs(error) <= 3) {
            if (!stable_) {
                stable_ = true;
                stableStarted_ = in.nowMs;
            }

            if (in.nowMs - stableStarted_ >= 200) {
                advance(in.nowMs);
            }

            out.state = state_;
            return out;
        }

        stable_ = false;

        // Virtual plant polarity: positive PWM increases RAW.
        // Not a measured physical motor polarity.
        constexpr float kp = 1.0f;
        constexpr int maxEffort = 80;

        const int effort = std::clamp(
            static_cast<int>(kp * error),
            -maxEffort,
            maxEffort);

        out.simulatedPulseUs = 1500 + effort;

        return out;
    }

    bool active() const {
        return state_ == SweepState::Left ||
               state_ == SweepState::Center ||
               state_ == SweepState::Right ||
               state_ == SweepState::ReturnCenter;
    }

    SweepState state() const {
        return state_;
    }

    unsigned cycle() const {
        return cycle_;
    }

private:
    CalibrationRecord record_{};
    SweepState state_ = SweepState::Idle;

    unsigned cycle_ = 0;
    uint32_t phaseStarted_ = 0;
    uint32_t stableStarted_ = 0;
    bool stable_ = false;

    const char* fault_ = nullptr;

    void fail(const char* reason) {
        state_ = SweepState::Fault;
        fault_ = reason;
    }

    SweepOutput stop(const char* reason) {
        fail(reason);

        SweepOutput out{};
        out.state = state_;
        out.fault = fault_;

        return out;
    }

    void advance(uint32_t nowMs) {
        stable_ = false;
        phaseStarted_ = nowMs;

        switch (state_) {
            case SweepState::Left:
                state_ = SweepState::Center;
                break;

            case SweepState::Center:
                state_ = SweepState::Right;
                break;

            case SweepState::Right:
                state_ = SweepState::ReturnCenter;
                break;

            case SweepState::ReturnCenter:
                ++cycle_;
                state_ = cycle_ >= 3
                    ? SweepState::Done
                    : SweepState::Left;
                break;

            default:
                break;
        }
    }
};

} // namespace mitt_cal
