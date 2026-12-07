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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace mitt_hardware {
namespace {

BridgeConfig vehicle3_config() {
    BridgeConfig cfg;
    cfg.wheel_radius_m = 0.0975;
    cfg.wheelbase_m = 0.535;
    cfg.track_width_m = 0.442;
    cfg.max_steering_rad = 0.3927;
    cfg.status_timeout_s = 0.25;
    return cfg;
}

TEST(MittHardwareBridgeTest, RejectsInvalidConfig) {
    BridgeConfig cfg = vehicle3_config();
    EXPECT_TRUE(Bridge::valid_config(cfg));

    cfg.wheel_radius_m = 0.0;
    EXPECT_FALSE(Bridge::valid_config(cfg));

    cfg = vehicle3_config();
    cfg.wheelbase_m = -0.5;
    EXPECT_FALSE(Bridge::valid_config(cfg));

    cfg = vehicle3_config();
    cfg.track_width_m = -0.1;
    EXPECT_FALSE(Bridge::valid_config(cfg));

    cfg = vehicle3_config();
    cfg.status_timeout_s = 0.0;
    EXPECT_FALSE(Bridge::valid_config(cfg));
}

TEST(MittHardwareBridgeTest, AckermannRoundTripLeftAndRight) {
    const Bridge bridge(vehicle3_config());

    for (double target : {-0.34, -0.15, 0.0, 0.15, 0.34}) {
        double left = 0.0;
        double right = 0.0;
        bridge.bicycle_to_ackermann(target, left, right);

        if (target > 0.0) {
            EXPECT_GT(left, target);
            EXPECT_LT(right, target);
        } else if (target < 0.0) {
            EXPECT_LT(right, target);
            EXPECT_GT(left, target);
        } else {
            EXPECT_DOUBLE_EQ(left, 0.0);
            EXPECT_DOUBLE_EQ(right, 0.0);
        }

        JointCommands cmd;
        cmd.front_left_steer_rad = left;
        cmd.front_right_steer_rad = right;
        cmd.rear_left_wheel_rad_s = 10.0;
        cmd.rear_right_wheel_rad_s = 10.0;

        const DbwCommandSample dbw = bridge.command_to_dbw(cmd);
        EXPECT_NEAR(dbw.steering_angle_rad, target, 1e-6);
        EXPECT_NEAR(dbw.speed_mps, 10.0 * 0.0975, 1e-6);
    }
}

TEST(MittHardwareBridgeTest, ClampsSteeringAndSanitizesNaNCommands) {
    const Bridge bridge(vehicle3_config());

    JointCommands cmd;
    cmd.front_left_steer_rad = 0.8;
    cmd.front_right_steer_rad = 0.7;
    cmd.rear_left_wheel_rad_s = std::numeric_limits<double>::quiet_NaN();
    cmd.rear_right_wheel_rad_s = 4.0;

    const DbwCommandSample dbw = bridge.command_to_dbw(cmd);
    EXPECT_NEAR(dbw.steering_angle_rad, 0.3927, 1e-9);
    EXPECT_NEAR(dbw.speed_mps, 2.0 * 0.0975, 1e-9);

    JointCommands nan_cmd;
    nan_cmd.front_left_steer_rad = std::numeric_limits<double>::quiet_NaN();
    nan_cmd.front_right_steer_rad = std::numeric_limits<double>::infinity();
    const DbwCommandSample safe = bridge.command_to_dbw(nan_cmd);
    EXPECT_DOUBLE_EQ(safe.steering_angle_rad, 0.0);
    EXPECT_DOUBLE_EQ(safe.speed_mps, 0.0);
}

TEST(MittHardwareBridgeTest, UpdatesAllJointStatesAndIntegratesWheelPositions) {
    const Bridge bridge(vehicle3_config());
    JointStates states;

    DbwStatusSample status;
    status.steering_angle_rad = 0.20;
    status.wheel_speed_mps = 0.975;  // 10 rad/s at r = 0.0975 m

    bridge.update_states(&status, true, 0.1, states);
    EXPECT_GT(states.front_left_steer_pos, 0.20);
    EXPECT_LT(states.front_right_steer_pos, 0.20);
    EXPECT_NEAR(states.rear_left_wheel_vel, 10.0, 1e-6);
    EXPECT_NEAR(states.rear_right_wheel_vel, 10.0, 1e-6);
    EXPECT_NEAR(states.front_left_wheel_vel, 10.0, 1e-6);
    EXPECT_NEAR(states.front_right_wheel_vel, 10.0, 1e-6);
    EXPECT_NEAR(states.rear_left_wheel_pos, 1.0, 1e-6);
    EXPECT_NEAR(states.rear_right_wheel_pos, 1.0, 1e-6);
    EXPECT_NEAR(states.front_left_wheel_pos, 1.0, 1e-6);
    EXPECT_NEAR(states.front_right_wheel_pos, 1.0, 1e-6);

    // Stale status zeroes velocity and stops integrating wheel positions while holding last steer.
    const double held_left = states.front_left_steer_pos;
    bridge.update_states(&status, false, 0.1, states);
    EXPECT_DOUBLE_EQ(states.front_left_steer_pos, held_left);
    EXPECT_DOUBLE_EQ(states.rear_left_wheel_vel, 0.0);
    EXPECT_DOUBLE_EQ(states.rear_right_wheel_vel, 0.0);
    EXPECT_DOUBLE_EQ(states.front_left_wheel_vel, 0.0);
    EXPECT_DOUBLE_EQ(states.front_right_wheel_vel, 0.0);
    EXPECT_NEAR(states.rear_left_wheel_pos, 1.0, 1e-6);
}

TEST(MittHardwareBridgeTest, HandlesUncalibratedNaNStatusSafely) {
    const Bridge bridge(vehicle3_config());
    JointStates states;

    DbwStatusSample status;
    status.steering_angle_rad = std::numeric_limits<double>::quiet_NaN();
    status.wheel_speed_mps = std::numeric_limits<double>::quiet_NaN();

    bridge.update_states(&status, true, 0.05, states);
    EXPECT_TRUE(std::isfinite(states.front_left_steer_pos));
    EXPECT_TRUE(std::isfinite(states.front_right_steer_pos));
    EXPECT_DOUBLE_EQ(states.rear_left_wheel_vel, 0.0);
    EXPECT_DOUBLE_EQ(states.rear_left_wheel_pos, 0.0);
}

}  // namespace
}  // namespace mitt_hardware
