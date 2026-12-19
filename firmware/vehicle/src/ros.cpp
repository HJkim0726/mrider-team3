#include "ros.hpp"
#include "vehicle_config.hpp"

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <mitt_msgs/msg/dbw_command.h>
#include <mitt_msgs/msg/dbw_status.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>

#include <algorithm>
#include <cmath>
#include <ctime>

extern "C" int clock_gettime(clockid_t, struct timespec *time) {
    // Unwrap micros() before doing any 32-bit arithmetic.
    static uint32_t previous;
    static uint64_t elapsed;
    const uint32_t now = micros();
    elapsed += uint32_t(now - previous);
    previous = now;
    time->tv_sec = elapsed / 1000000;
    time->tv_nsec = (elapsed % 1000000) * 1000;
    return 0;
}

namespace mitt {
namespace {
constexpr uint32_t statusPeriodUs = 16667; // scheduling headroom above the 50 Hz target
constexpr uint32_t pingPeriodUs = 250000;
constexpr uint32_t syncPeriodUs = 30000000;
constexpr int64_t nsPerSecond = 1000000000;
// With effort commands the laptop's marker_steering node sits between mitt_hardware and the
// Teensy (control.hpp, SteeringConfig::effortCommand), so both DBW topics move.
constexpr bool effortCommand = vehicleConfig.steering.effortCommand;
constexpr const char *commandTopic =
    effortCommand ? "/mitt/dbw/effort_command" : "/mitt/dbw/command";
constexpr const char *statusTopic = effortCommand ? "/mitt/dbw/teensy_status" : "/mitt/dbw/status";

static_assert(int(Mode::estop) == mitt_msgs__msg__DbwStatus__MODE_ESTOP &&
              int(Mode::manual) == mitt_msgs__msg__DbwStatus__MODE_MANUAL_RC &&
              int(Mode::autonomous) == mitt_msgs__msg__DbwStatus__MODE_AUTONOMOUS);
static_assert(int(encoder) == mitt_msgs__msg__DbwStatus__FAULT_ENCODER &&
              int(staleCommand) == mitt_msgs__msg__DbwStatus__FAULT_SETPOINT_STALE &&
              int(atLimit) == mitt_msgs__msg__DbwStatus__FAULT_AT_LIMIT &&
              int(stall) == mitt_msgs__msg__DbwStatus__FAULT_STALL &&
              int(rcLoss) == mitt_msgs__msg__DbwStatus__FAULT_RC_LOSS &&
              int(estopInput) == mitt_msgs__msg__DbwStatus__FAULT_ESTOP_INPUT &&
              int(calibrationMissing) == mitt_msgs__msg__DbwStatus__FAULT_CALIBRATION &&
              int(controlTiming) == mitt_msgs__msg__DbwStatus__FAULT_CONTROL_TIMING);

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_subscription_t commandSub;
rcl_publisher_t statusPub, imuPub;
rclc_executor_t executor;
mitt_msgs__msg__DbwCommand incoming{};
Command command;
enum class Entities { none, context, node, subscriber, statusPublisher, imuPublisher, executor };
Entities entities = Entities::none;
bool ready = false;
uint32_t lastStatus = 0, lastPing = 0, lastSync = 0;

builtin_interfaces__msg__Time stamp(uint32_t measuredUs) {
    const int64_t epoch = rmw_uros_epoch_nanos();
    const int64_t nanos = epoch - int64_t(uint32_t(micros() - measuredUs)) * 1000;
    return {static_cast<int32_t>(nanos / nsPerSecond),
            static_cast<uint32_t>(nanos % nsPerSecond)};
}

void receiveCommand(const void *message) {
    const auto &msg = *static_cast<const mitt_msgs__msg__DbwCommand *>(message);
    const int64_t sent = msg.stamp.sec * nsPerSecond + msg.stamp.nanosec;
    const int64_t age = rmw_uros_epoch_nanos() - sent;
    if (!std::isfinite(msg.steering_angle) || !std::isfinite(msg.speed) ||
        sent <= 0 || msg.stamp.nanosec >= nsPerSecond ||
        age < -50000000 || age > int64_t(commandTimeoutUs) * 1000) {
        command = {};
        return;
    }
    const uint32_t now = micros();
    command = {msg.steering_angle, msg.speed,
               now - uint32_t(std::max<int64_t>(0, age / 1000)), true};
}

bool connect() {
    allocator = rcl_get_default_allocator();
    rcl_init_options_t options = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&options, allocator) != RCL_RET_OK) return false;
    support = {};
    const bool started = rcl_init_options_set_domain_id(&options, rosDomain) == RCL_RET_OK &&
        rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator) == RCL_RET_OK;
    const auto optionsFini = rcl_init_options_fini(&options);
    if (!started) {
        if (rcl_context_is_valid(&support.context)) {
            const auto shutdown = rcl_shutdown(&support.context);
            const auto fini = rcl_context_fini(&support.context);
            (void)shutdown;
            (void)fini;
        }
        return false;
    }
    entities = Entities::context;
    if (optionsFini != RCL_RET_OK) return false;
    auto *context = rcl_context_get_rmw_context(&support.context);
    rmw_uros_set_context_entity_creation_session_timeout(context, 50);
    rmw_uros_set_context_entity_destroy_session_timeout(context, 0);

    node = rcl_get_zero_initialized_node();
    if (rclc_node_init_default(&node, "mitt_teensy", "", &support) != RCL_RET_OK) return false;
    entities = Entities::node;

    commandSub = rcl_get_zero_initialized_subscription();
    auto qos = rmw_qos_profile_sensor_data;
    qos.depth = 1;
    if (rclc_subscription_init(&commandSub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(mitt_msgs, msg, DbwCommand),
            commandTopic, &qos) != RCL_RET_OK) return false;
    entities = Entities::subscriber;

    statusPub = rcl_get_zero_initialized_publisher();
    if (rclc_publisher_init_best_effort(&statusPub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(mitt_msgs, msg, DbwStatus),
            statusTopic) != RCL_RET_OK) return false;
    entities = Entities::statusPublisher;

    imuPub = rcl_get_zero_initialized_publisher();
    if (rclc_publisher_init_best_effort(&imuPub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
            "/imu/data") != RCL_RET_OK) return false;
    entities = Entities::imuPublisher;

    executor = rclc_executor_get_zero_initialized_executor();
    if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) return false;
    entities = Entities::executor;
    return rclc_executor_add_subscription(&executor, &commandSub, &incoming,
               receiveCommand, ON_NEW_DATA) == RCL_RET_OK &&
           rmw_uros_sync_session(25) == RMW_RET_OK;
}

void ignore(rcl_ret_t) {}

void disconnect() {
    ready = false;
    command = {};
    switch (entities) {
        case Entities::executor: ignore(rclc_executor_fini(&executor)); [[fallthrough]];
        case Entities::imuPublisher: ignore(rcl_publisher_fini(&imuPub, &node)); [[fallthrough]];
        case Entities::statusPublisher: ignore(rcl_publisher_fini(&statusPub, &node)); [[fallthrough]];
        case Entities::subscriber: ignore(rcl_subscription_fini(&commandSub, &node)); [[fallthrough]];
        case Entities::node: ignore(rcl_node_fini(&node)); [[fallthrough]];
        case Entities::context: ignore(rclc_support_fini(&support)); [[fallthrough]];
        case Entities::none: break;
    }
    entities = Entities::none;
    rcl_reset_error();
}

void publishStatus(const ControlFeedback &feedback, uint32_t measuredUs) {
    mitt_msgs__msg__DbwStatus msg{};
    msg.stamp = stamp(measuredUs);
    msg.steering_angle = feedback.steeringRad;
    msg.steering_setpoint = feedback.steeringSetpointRad;
    msg.wheel_speed = feedback.wheelSpeedMps;
    msg.drive_ticks = feedback.driveTicks;
    msg.mode = static_cast<uint8_t>(feedback.mode);
    msg.faults = feedback.faults;
    if (rcl_publish(&statusPub, &msg, nullptr) != RCL_RET_OK) disconnect();
}
} // namespace

void startRos() {
    Serial.begin(115200);
    set_microros_serial_transports(Serial);
    lastPing = micros() - pingPeriodUs;
}

Command pollRos(const ControlFeedback &feedback, uint32_t measuredUs) {
    const uint32_t now = micros();
    if (now - lastPing >= pingPeriodUs) {
        lastPing = now;
        if (rmw_uros_ping_agent(5, 1) != RMW_RET_OK) {
            disconnect();
        } else if (!ready) {
            ready = connect();
            if (ready) {
                lastSync = micros();
                lastStatus = lastSync - statusPeriodUs;
            } else {
                disconnect();
            }
        }
    }
    if (!ready) return {};

    const uint32_t syncAt = micros();
    if (syncAt - lastSync >= syncPeriodUs) {
        if (rmw_uros_sync_session(25) != RMW_RET_OK) {
            disconnect();
            return {};
        }
        lastSync = syncAt;
    }
    const rcl_ret_t result = rclc_executor_spin_some(&executor, 0);
    if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT) {
        disconnect();
        return {};
    }
    const uint32_t publishAt = micros();
    if (publishAt - lastStatus >= statusPeriodUs) {
        lastStatus += statusPeriodUs;
        if (publishAt - lastStatus >= statusPeriodUs) lastStatus = publishAt;
        publishStatus(feedback, measuredUs);
    }
    if (command.valid && micros() - command.receivedUs > commandTimeoutUs) command = {};
    return command;
}

void publishImu(const ImuSample &sample) {
    if (!ready) return;
    static char frame[] = "imu_link";
    sensor_msgs__msg__Imu msg{};
    msg.header.stamp = stamp(sample.measuredUs);
    msg.header.frame_id = {frame, sizeof(frame) - 1, sizeof(frame)};
    const auto &q = sample.orientation;
    msg.orientation = {q[0], q[1], q[2], q[3]};
    const auto &w = sample.angularVelocity;
    msg.angular_velocity = {w[0], w[1], w[2]};
    const auto &a = sample.acceleration;
    msg.linear_acceleration = {a[0], a[1], a[2]};
    // Zero covariance tells ROS the covariance is unknown.
    if (rcl_publish(&imuPub, &msg, nullptr) != RCL_RET_OK) disconnect();
}
} // namespace mitt
