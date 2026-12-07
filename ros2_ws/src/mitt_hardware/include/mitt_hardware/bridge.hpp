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

#pragma once

#include <cstdint>

namespace mitt_hardware {

struct BridgeConfig {
    double wheel_radius_m = 0.09;       // m
    double wheelbase_m = 0.63;          // m
    double track_width_m = 0.46;        // m
    double max_steering_rad = 0.3927;   // rad (+/- 22.5 deg per DbwCommand.msg)
    double status_timeout_s = 0.25;     // s (safety.md failsafe row 2)
};

struct JointCommands {
    double front_left_steer_rad = 0.0;
    double front_right_steer_rad = 0.0;
    double rear_left_wheel_rad_s = 0.0;
    double rear_right_wheel_rad_s = 0.0;
};

struct DbwCommandSample {
    double steering_angle_rad = 0.0;
    double speed_mps = 0.0;
};

struct DbwStatusSample {
    double steering_angle_rad = 0.0;
    double wheel_speed_mps = 0.0;
    int32_t drive_ticks = 0;
    uint8_t mode = 0;
    uint16_t faults = 0;
};

struct JointStates {
    double front_left_steer_pos = 0.0;
    double front_right_steer_pos = 0.0;
    double rear_left_wheel_pos = 0.0;
    double rear_left_wheel_vel = 0.0;
    double rear_right_wheel_pos = 0.0;
    double rear_right_wheel_vel = 0.0;
    double front_left_wheel_pos = 0.0;
    double front_left_wheel_vel = 0.0;
    double front_right_wheel_pos = 0.0;
    double front_right_wheel_vel = 0.0;
};

// Pure kinematic and safety conversion between ros2_control joint arrays
// and micro-ROS DbwCommand/DbwStatus messages.
class Bridge {
public:
    explicit Bridge(const BridgeConfig & config);

    static bool valid_config(const BridgeConfig & config);

    // Converts per-wheel Ackermann commands into a single bicycle DbwCommand.
    DbwCommandSample command_to_dbw(const JointCommands & cmd) const;

    // Converts a bicycle center steering angle (rad) into left/right Ackermann wheel angles (rad).
    void bicycle_to_ackermann(double steering_rad, double & left_rad, double & right_rad) const;

    // Updates all 10 joint states from the latest DbwStatus sample (or holds safe zero velocity if stale).
    void update_states(
        const DbwStatusSample * status, bool status_fresh, double dt_s, JointStates & states) const;

    const BridgeConfig & config() const { return config_; }

private:
    BridgeConfig config_;
};

}  // namespace mitt_hardware
