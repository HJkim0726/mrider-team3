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

#include "mitt_hardware/mitt_system.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <unordered_map>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mitt_hardware {
namespace {

constexpr const char * kLogger = "mitt_hardware";
constexpr const char * kFrontLeftSteer = "front_left_steer_joint";
constexpr const char * kFrontRightSteer = "front_right_steer_joint";
constexpr const char * kRearLeftWheel = "rear_left_wheel_joint";
constexpr const char * kRearRightWheel = "rear_right_wheel_joint";
constexpr const char * kFrontLeftWheel = "front_left_wheel_joint";
constexpr const char * kFrontRightWheel = "front_right_wheel_joint";

bool parse_double_param(
    const std::unordered_map<std::string, std::string> & params,
    const std::string & name,
    double & out) {
    const auto it = params.find(name);
    if (it == params.end()) {
        return true;
    }
    try {
        size_t consumed = 0;
        const double parsed = std::stod(it->second, &consumed);
        if (consumed != it->second.size() || !std::isfinite(parsed)) {
            return false;
        }
        out = parsed;
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

bool has_interface(
    const std::vector<hardware_interface::InterfaceInfo> & list,
    const std::string & name) {
    return std::any_of(list.begin(), list.end(), [&](const auto & iface) {
        return iface.name == name;
    });
}

bool validate_joint(
    const std::unordered_map<std::string, const hardware_interface::ComponentInfo *> & joints,
    const std::string & name,
    const std::vector<std::string> & required_cmd,
    const std::vector<std::string> & required_state) {
    const auto it = joints.find(name);
    if (it == joints.end()) {
        RCLCPP_ERROR(rclcpp::get_logger(kLogger), "URDF missing required joint '%s'", name.c_str());
        return false;
    }
    const auto & joint = *it->second;
    if (joint.command_interfaces.size() != required_cmd.size()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLogger),
            "Joint '%s' has %zu command interfaces, expected %zu",
            name.c_str(), joint.command_interfaces.size(), required_cmd.size());
        return false;
    }
    for (const auto & iface : required_cmd) {
        if (!has_interface(joint.command_interfaces, iface)) {
            RCLCPP_ERROR(
                rclcpp::get_logger(kLogger),
                "Joint '%s' missing command interface '%s'", name.c_str(), iface.c_str());
            return false;
        }
    }
    if (joint.state_interfaces.size() != required_state.size()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLogger),
            "Joint '%s' has %zu state interfaces, expected %zu",
            name.c_str(), joint.state_interfaces.size(), required_state.size());
        return false;
    }
    for (const auto & iface : required_state) {
        if (!has_interface(joint.state_interfaces, iface)) {
            RCLCPP_ERROR(
                rclcpp::get_logger(kLogger),
                "Joint '%s' missing state interface '%s'", name.c_str(), iface.c_str());
            return false;
        }
    }
    return true;
}

const char * mode_name(uint8_t mode) {
    switch (mode) {
        case mitt_msgs::msg::DbwStatus::MODE_ESTOP: return "ESTOP";
        case mitt_msgs::msg::DbwStatus::MODE_MANUAL_RC: return "MANUAL_RC";
        case mitt_msgs::msg::DbwStatus::MODE_AUTONOMOUS: return "AUTONOMOUS";
        default: return "UNKNOWN";
    }
}

}  // namespace

hardware_interface::CallbackReturn MittSystem::on_init(
    const hardware_interface::HardwareInfo & info) {
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & params = info_.hardware_parameters;
    if (!parse_double_param(params, "wheel_radius", config_.wheel_radius_m) ||
        !parse_double_param(params, "wheelbase", config_.wheelbase_m) ||
        !parse_double_param(params, "track_width", config_.track_width_m) ||
        !parse_double_param(params, "max_steering_rad", config_.max_steering_rad) ||
        !parse_double_param(params, "status_timeout_s", config_.status_timeout_s) ||
        !parse_double_param(params, "activate_timeout_s", activate_timeout_s_)) {
        RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Invalid numeric hardware parameter in URDF");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (!Bridge::valid_config(config_) || !std::isfinite(activate_timeout_s_) ||
        activate_timeout_s_ < 0.0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLogger),
            "Invalid hardware geometry/timeout: wheel_radius=%.4f wheelbase=%.4f track=%.4f "
            "max_steer=%.4f status_timeout=%.3f activate_timeout=%.3f",
            config_.wheel_radius_m, config_.wheelbase_m, config_.track_width_m,
            config_.max_steering_rad, config_.status_timeout_s, activate_timeout_s_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (const auto it = params.find("command_topic"); it != params.end() && !it->second.empty()) {
        command_topic_ = it->second;
    }
    if (const auto it = params.find("status_topic"); it != params.end() && !it->second.empty()) {
        status_topic_ = it->second;
    }

    std::unordered_map<std::string, const hardware_interface::ComponentInfo *> joints;
    for (const auto & joint : info_.joints) {
        joints.emplace(joint.name, &joint);
    }

    const bool joints_ok =
        validate_joint(joints, kFrontLeftSteer, {hardware_interface::HW_IF_POSITION},
                       {hardware_interface::HW_IF_POSITION}) &&
        validate_joint(joints, kFrontRightSteer, {hardware_interface::HW_IF_POSITION},
                       {hardware_interface::HW_IF_POSITION}) &&
        validate_joint(joints, kRearLeftWheel, {hardware_interface::HW_IF_VELOCITY},
                       {hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_POSITION}) &&
        validate_joint(joints, kRearRightWheel, {hardware_interface::HW_IF_VELOCITY},
                       {hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_POSITION}) &&
        validate_joint(joints, kFrontLeftWheel, {},
                       {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY}) &&
        validate_joint(joints, kFrontRightWheel, {},
                       {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY});
    if (!joints_ok) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    bridge_ = std::make_unique<Bridge>(config_);
    RCLCPP_INFO(
        rclcpp::get_logger(kLogger),
        "Configured MittSystem (wheel_radius=%.4f m, wheelbase=%.4f m, track_width=%.4f m, "
        "status_timeout=%.3f s, activate_timeout=%.1f s)",
        config_.wheel_radius_m, config_.wheelbase_m, config_.track_width_m,
        config_.status_timeout_s, activate_timeout_s_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MittSystem::on_configure(
    const rclcpp_lifecycle::State &) {
    node_ = std::make_shared<rclcpp::Node>("mitt_hardware");
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);

    // Match Teensy micro-ROS BestEffort sensor_data QoS on both topics (firmware/vehicle/src/ros.cpp).
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    command_pub_ = node_->create_publisher<mitt_msgs::msg::DbwCommand>(command_topic_, qos);
    status_sub_ = node_->create_subscription<mitt_msgs::msg::DbwStatus>(
        status_topic_, qos,
        [this](const mitt_msgs::msg::DbwStatus::SharedPtr msg) { on_status(msg); });

    has_status_ = false;
    stale_warned_ = false;
    mode_logged_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MittSystem::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> out;
    out.reserve(10);
    out.emplace_back(kFrontLeftSteer, hardware_interface::HW_IF_POSITION, &states_.front_left_steer_pos);
    out.emplace_back(kFrontRightSteer, hardware_interface::HW_IF_POSITION, &states_.front_right_steer_pos);
    out.emplace_back(kRearLeftWheel, hardware_interface::HW_IF_VELOCITY, &states_.rear_left_wheel_vel);
    out.emplace_back(kRearLeftWheel, hardware_interface::HW_IF_POSITION, &states_.rear_left_wheel_pos);
    out.emplace_back(kRearRightWheel, hardware_interface::HW_IF_VELOCITY, &states_.rear_right_wheel_vel);
    out.emplace_back(kRearRightWheel, hardware_interface::HW_IF_POSITION, &states_.rear_right_wheel_pos);
    out.emplace_back(kFrontLeftWheel, hardware_interface::HW_IF_POSITION, &states_.front_left_wheel_pos);
    out.emplace_back(kFrontLeftWheel, hardware_interface::HW_IF_VELOCITY, &states_.front_left_wheel_vel);
    out.emplace_back(kFrontRightWheel, hardware_interface::HW_IF_POSITION, &states_.front_right_wheel_pos);
    out.emplace_back(kFrontRightWheel, hardware_interface::HW_IF_VELOCITY, &states_.front_right_wheel_vel);
    return out;
}

std::vector<hardware_interface::CommandInterface> MittSystem::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> out;
    out.reserve(4);
    out.emplace_back(kFrontLeftSteer, hardware_interface::HW_IF_POSITION, &commands_.front_left_steer_rad);
    out.emplace_back(kFrontRightSteer, hardware_interface::HW_IF_POSITION, &commands_.front_right_steer_rad);
    out.emplace_back(kRearLeftWheel, hardware_interface::HW_IF_VELOCITY, &commands_.rear_left_wheel_rad_s);
    out.emplace_back(kRearRightWheel, hardware_interface::HW_IF_VELOCITY, &commands_.rear_right_wheel_rad_s);
    return out;
}

hardware_interface::CallbackReturn MittSystem::on_activate(
    const rclcpp_lifecycle::State &) {
    commands_ = JointCommands{};
    states_.rear_left_wheel_vel = 0.0;
    states_.rear_right_wheel_vel = 0.0;
    states_.front_left_wheel_vel = 0.0;
    states_.front_right_wheel_vel = 0.0;
    stale_warned_ = false;
    mode_logged_ = false;

    if (activate_timeout_s_ > 0.0) {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(activate_timeout_s_));
        while (rclcpp::ok()) {
            executor_->spin_some();
            const auto now = std::chrono::steady_clock::now();
            if (status_is_fresh(now)) {
                break;
            }
            if (now >= deadline) {
                RCLCPP_ERROR(
                    rclcpp::get_logger(kLogger),
                    "Timed out after %.1f s waiting for fresh DbwStatus on '%s'. "
                    "Check Teensy power, micro_ros_agent, and ROS_DOMAIN_ID.",
                    activate_timeout_s_, status_topic_.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    } else {
        executor_->spin_some();
    }

    if (has_status_ && status_is_fresh(std::chrono::steady_clock::now())) {
        bridge_->update_states(&latest_status_, true, 0.0, states_);
    }

    RCLCPP_INFO(rclcpp::get_logger(kLogger), "MittSystem active");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MittSystem::on_deactivate(
    const rclcpp_lifecycle::State &) {
    commands_ = JointCommands{};
    publish_command(0.0, 0.0);
    RCLCPP_INFO(rclcpp::get_logger(kLogger), "MittSystem deactivated (neutral command sent)");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MittSystem::on_cleanup(
    const rclcpp_lifecycle::State &) {
    status_sub_.reset();
    command_pub_.reset();
    if (executor_ && node_) {
        executor_->remove_node(node_);
    }
    executor_.reset();
    node_.reset();
    has_status_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MittSystem::read(
    const rclcpp::Time &, const rclcpp::Duration & period) {
    executor_->spin_some();

    const auto now = std::chrono::steady_clock::now();
    const bool fresh = status_is_fresh(now);

    if (!fresh && !stale_warned_) {
        RCLCPP_ERROR(
            rclcpp::get_logger(kLogger),
            "DbwStatus on '%s' is stale (> %.0f ms); zeroing reported wheel velocity until link recovers",
            status_topic_.c_str(), config_.status_timeout_s * 1000.0);
        stale_warned_ = true;
    } else if (fresh && stale_warned_) {
        RCLCPP_INFO(
            rclcpp::get_logger(kLogger),
            "DbwStatus on '%s' resumed", status_topic_.c_str());
        stale_warned_ = false;
    }

    if (fresh && (!mode_logged_ || latest_status_.mode != last_mode_ ||
                  latest_status_.faults != last_faults_)) {
        if (latest_status_.faults != 0) {
            RCLCPP_WARN(
                rclcpp::get_logger(kLogger),
                "DBW mode=%s faults=0x%04x",
                mode_name(latest_status_.mode), latest_status_.faults);
        } else {
            RCLCPP_INFO(
                rclcpp::get_logger(kLogger),
                "DBW mode=%s faults=0x0000",
                mode_name(latest_status_.mode));
        }
        mode_logged_ = true;
        last_mode_ = latest_status_.mode;
        last_faults_ = latest_status_.faults;
    }

    bridge_->update_states(has_status_ ? &latest_status_ : nullptr, fresh, period.seconds(), states_);
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type MittSystem::write(
    const rclcpp::Time &, const rclcpp::Duration &) {
    const DbwCommandSample dbw = bridge_->command_to_dbw(commands_);
    publish_command(dbw.steering_angle_rad, dbw.speed_mps);
    return hardware_interface::return_type::OK;
}

void MittSystem::on_status(const mitt_msgs::msg::DbwStatus::SharedPtr msg) {
    latest_status_.steering_angle_rad = msg->steering_angle;
    latest_status_.wheel_speed_mps = msg->wheel_speed;
    latest_status_.drive_ticks = msg->drive_ticks;
    latest_status_.mode = msg->mode;
    latest_status_.faults = msg->faults;
    has_status_ = true;
    last_status_rx_ = std::chrono::steady_clock::now();
}

bool MittSystem::status_is_fresh(std::chrono::steady_clock::time_point now) const {
    if (!has_status_) {
        return false;
    }
    const double age_s = std::chrono::duration<double>(now - last_status_rx_).count();
    return age_s <= config_.status_timeout_s;
}

void MittSystem::publish_command(double steering_rad, double speed_mps) {
    if (!command_pub_ || !node_) {
        return;
    }
    mitt_msgs::msg::DbwCommand msg;
    msg.stamp = node_->now();
    msg.steering_angle = static_cast<float>(steering_rad);
    msg.speed = static_cast<float>(speed_mps);
    command_pub_->publish(msg);
}

}  // namespace mitt_hardware

PLUGINLIB_EXPORT_CLASS(mitt_hardware::MittSystem, hardware_interface::SystemInterface)
