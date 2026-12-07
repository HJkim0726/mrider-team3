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

#include "mitt_hardware/bridge.hpp"

#include <algorithm>
#include <cmath>

namespace mitt_hardware {
namespace {

constexpr double kZeroEpsilon = 1e-9;
constexpr double kDenomEpsilon = 1e-6;
constexpr double kMaxIntegrationDtS = 0.5;

double finite_or_zero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

}  // namespace

Bridge::Bridge(const BridgeConfig & config) : config_(config) {}

bool Bridge::valid_config(const BridgeConfig & config) {
    return std::isfinite(config.wheel_radius_m) && config.wheel_radius_m > 0.0 &&
           std::isfinite(config.wheelbase_m) && config.wheelbase_m > 0.0 &&
           std::isfinite(config.track_width_m) && config.track_width_m >= 0.0 &&
           std::isfinite(config.max_steering_rad) && config.max_steering_rad > 0.0 &&
           config.max_steering_rad < 1.5 &&
           std::isfinite(config.status_timeout_s) && config.status_timeout_s > 0.0;
}

DbwCommandSample Bridge::command_to_dbw(const JointCommands & cmd) const {
    const double fl = finite_or_zero(cmd.front_left_steer_rad);
    const double fr = finite_or_zero(cmd.front_right_steer_rad);
    const double rl_vel = finite_or_zero(cmd.rear_left_wheel_rad_s);
    const double rr_vel = finite_or_zero(cmd.rear_right_wheel_rad_s);

    // Exact inverse Ackermann: cot(delta) = 0.5 * (cot(delta_L) + cot(delta_R)).
    const double tl = std::tan(fl);
    const double tr = std::tan(fr);
    double steering_rad = 0.5 * (fl + fr);
    if (std::isfinite(tl) && std::isfinite(tr) &&
        (tl * tr > 0.0) && std::abs(tl + tr) > kZeroEpsilon) {
        steering_rad = std::atan((2.0 * tl * tr) / (tl + tr));
    }
    steering_rad = std::clamp(steering_rad, -config_.max_steering_rad, config_.max_steering_rad);

    const double speed_mps = 0.5 * (rl_vel + rr_vel) * config_.wheel_radius_m;
    return {steering_rad, speed_mps};
}

void Bridge::bicycle_to_ackermann(
    double steering_rad, double & left_rad, double & right_rad) const {
    if (!std::isfinite(steering_rad) || std::abs(steering_rad) < kZeroEpsilon) {
        left_rad = 0.0;
        right_rad = 0.0;
        return;
    }
    const double clamped =
        std::clamp(steering_rad, -config_.max_steering_rad, config_.max_steering_rad);
    const double tan_delta = std::tan(clamped);
    const double half_track = 0.5 * config_.track_width_m;
    const double den_left = config_.wheelbase_m - half_track * tan_delta;
    const double den_right = config_.wheelbase_m + half_track * tan_delta;
    if (den_left > kDenomEpsilon && den_right > kDenomEpsilon) {
        left_rad = std::atan2(config_.wheelbase_m * tan_delta, den_left);
        right_rad = std::atan2(config_.wheelbase_m * tan_delta, den_right);
    } else {
        left_rad = clamped;
        right_rad = clamped;
    }
}

void Bridge::update_states(
    const DbwStatusSample * status, bool status_fresh, double dt_s, JointStates & states) const {
    const double safe_dt =
        (std::isfinite(dt_s) && dt_s > 0.0) ? std::min(dt_s, kMaxIntegrationDtS) : 0.0;

    if (status == nullptr || !status_fresh) {
        states.rear_left_wheel_vel = 0.0;
        states.rear_right_wheel_vel = 0.0;
        states.front_left_wheel_vel = 0.0;
        states.front_right_wheel_vel = 0.0;
        return;
    }

    if (std::isfinite(status->steering_angle_rad)) {
        bicycle_to_ackermann(
            status->steering_angle_rad, states.front_left_steer_pos, states.front_right_steer_pos);
    }

    const double speed_mps = finite_or_zero(status->wheel_speed_mps);
    const double omega_rad_s = speed_mps / config_.wheel_radius_m;
    const double delta_rad = omega_rad_s * safe_dt;

    // Shared rear encoder (ADR C) and kinematic estimate for passive front wheels (URDF note).
    states.rear_left_wheel_vel = omega_rad_s;
    states.rear_right_wheel_vel = omega_rad_s;
    states.front_left_wheel_vel = omega_rad_s;
    states.front_right_wheel_vel = omega_rad_s;

    states.rear_left_wheel_pos += delta_rad;
    states.rear_right_wheel_pos += delta_rad;
    states.front_left_wheel_pos += delta_rad;
    states.front_right_wheel_pos += delta_rad;
}

}  // namespace mitt_hardware
