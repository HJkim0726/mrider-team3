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

#include "mitt_hardware/bridge.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <mitt_msgs/msg/dbw_command.hpp>
#include <mitt_msgs/msg/dbw_status.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

namespace mitt_hardware {

class MittSystem : public hardware_interface::SystemInterface {
public:
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo & info) override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

    hardware_interface::return_type write(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    void on_status(const mitt_msgs::msg::DbwStatus::SharedPtr msg);
    bool status_is_fresh(std::chrono::steady_clock::time_point now) const;
    void publish_command(double steering_rad, double speed_mps);

    BridgeConfig config_;
    std::unique_ptr<Bridge> bridge_;
    double activate_timeout_s_ = 5.0;
    std::string command_topic_ = "/mitt/dbw/command";
    std::string status_topic_ = "/mitt/dbw/status";

    JointCommands commands_{};
    JointStates states_{};

    rclcpp::Node::SharedPtr node_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
    rclcpp::Publisher<mitt_msgs::msg::DbwCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<mitt_msgs::msg::DbwStatus>::SharedPtr status_sub_;

    bool has_status_ = false;
    bool stale_warned_ = false;
    bool mode_logged_ = false;
    uint8_t last_mode_ = 0;
    uint16_t last_faults_ = 0;
    DbwStatusSample latest_status_{};
    std::chrono::steady_clock::time_point last_status_rx_{};
};

}  // namespace mitt_hardware
