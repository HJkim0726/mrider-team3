#pragma once

#include "cal_math.hpp"

namespace mitt_cal {

enum class AutoCalState {
    Idle,
    Left,
    Center,
    Right,
    ReturnCenter,
    Validate,
    Done,
    Failed
};

class SteeringAutoCal {
public:
    void start(float leftDeg, float rightDeg) {
        leftDeg_ = leftDeg;
        rightDeg_ = rightDeg;
        cycle_ = 0;
        result_ = SteeringCalResult{};
        state_ = AutoCalState::Left;
    }

    void abort() {
        result_ = SteeringCalResult{};
        result_.error = "Calibration aborted";
        state_ = AutoCalState::Failed;
    }

    void capture(uint16_t raw, bool sensorValid) {
        if (!active()) return;

        if (!sensorValid || raw > kAs5600MaxCount) {
            abort();
            return;
        }

        switch (state_) {
            case AutoCalState::Left:
                left_[cycle_] = raw;
                state_ = AutoCalState::Center;
                break;

            case AutoCalState::Center:
                center_[cycle_] = raw;
                state_ = AutoCalState::Right;
                break;

            case AutoCalState::Right:
                right_[cycle_] = raw;
                state_ = AutoCalState::ReturnCenter;
                break;

            case AutoCalState::ReturnCenter:
                if (std::abs(static_cast<int>(raw) -
                    static_cast<int>(center_[cycle_])) > 10) {
                    abort();
                    return;
                }

                ++cycle_;

                if (cycle_ < 3) {
                    state_ = AutoCalState::Left;
                } else {
                    state_ = AutoCalState::Validate;

                    result_ = computeRepeatedSteeringCal(
                        left_, center_, right_,
                        leftDeg_, rightDeg_);

                    state_ = result_.ok
                        ? AutoCalState::Done
                        : AutoCalState::Failed;
                }
                break;

            default:
                break;
        }
    }

    bool active() const {
        return state_ == AutoCalState::Left ||
               state_ == AutoCalState::Center ||
               state_ == AutoCalState::Right ||
               state_ == AutoCalState::ReturnCenter;
    }

    AutoCalState state() const {
        return state_;
    }

    unsigned cycle() const {
        return cycle_;
    }

    const SteeringCalResult& result() const {
        return result_;
    }

private:
    AutoCalState state_ = AutoCalState::Idle;

    uint16_t left_[3]{};
    uint16_t center_[3]{};
    uint16_t right_[3]{};

    unsigned cycle_ = 0;

    float leftDeg_ = 0.0f;
    float rightDeg_ = 0.0f;

    SteeringCalResult result_{};
};

}  // namespace mitt_cal
