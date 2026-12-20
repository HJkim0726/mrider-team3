#pragma once

#include <cstdint>

namespace mitt {

constexpr uint32_t controlPeriodUs = 5000;
constexpr uint32_t commandTimeoutUs = 500000;
constexpr int neutralUs = 1500;
constexpr float maxSteeringRad = 0.3927f;

enum class Mode : uint8_t { estop, manual, autonomous };
enum class RcMode : uint8_t { kill, manual, autonomous, unknown };
enum class Mux : uint8_t { master, slave, unknown };
enum Fault : uint16_t {
    encoder = 1, staleCommand = 2, atLimit = 4, stall = 8, rcLoss = 16,
    estopInput = 64, calibrationMissing = 128, controlTiming = 256
};

struct SteeringConfig {
    uint16_t lowCount = 0;
    uint16_t centerCount = 0;
    uint16_t highCount = 0;
    float radiansPerCount = 0;
    float kp = 0;
    float ki = 0;
    float kd = 0;
    int maxEffortUs = 0;
    int polarity = 0;
    // No trusted angle sensor: report steering as always healthy. No encoder, at-limit or
    // stall faults, and arming does not need a valid angle. steeringRad still carries the
    // AS5600 reading when one is valid, NaN otherwise. The steering PID is unchanged and runs
    // on the AS5600 reading, which is meaningless when the read fails.
    bool angleAlwaysOk = false;
    // The laptop closes the steering loop (vehicle 3: ArUco marker angle, mitt_control
    // marker_steering.py). The Teensy passes effort straight to the motor driver: in manual
    // the RC stick, steering the same way as the MUX's direct path (polarity not applied);
    // in autonomous the command's steering field read as left-positive effort, -1..1 of
    // maxEffortUs, through polarity. Implies angleAlwaysOk. The ROS topics become
    // /mitt/dbw/effort_command and /mitt/dbw/teensy_status, so a laptop that still sends
    // angles cannot reach a Teensy that reads them as effort.
    bool effortCommand = false;
};

struct DriveConfig {
    float metersPerTick = 0;
    float speedLimitMps = 0;
    float effortUsPerMps = 0;
    float slewUsPerSecond = 0;
    int maxEffortUs = 0;
    int polarity = 0;
    bool encoderReverse = false;
};

struct VehicleConfig {
    SteeringConfig steering;
    DriveConfig drive;
    bool receiverFailsafeVerified = false;
};

struct RcInput {
    float steering = 0, throttle = 0; // normalized stick deflection
    RcMode mode = RcMode::unknown;
    Mux mux = Mux::unknown;
    bool fresh = false;
};

struct Command {
    float steeringRad = 0;
    float speedMps = 0;
    uint32_t receivedUs = 0;
    bool valid = false;
};

struct BoardSample {
    bool senseLive = false;
    bool angleValid = false;
    uint16_t rawAngle = 0;
    int32_t driveTicks = 0;
    RcInput rc;
};

struct ControlInput {
    uint32_t nowUs;
    bool timingOk;
    BoardSample board;
    Command command;
};

struct ControlFeedback {
    float steeringRad = 0;
    float steeringSetpointRad = 0;
    float wheelSpeedMps = 0;
    int32_t driveTicks = 0;
    Mode mode = Mode::estop;
    uint16_t faults = 0;
};

struct Actuation {
    int steeringPulseUs = neutralUs;
    int drivePulseUs = neutralUs;
    bool relayEnabled = false;
};

struct ControlResult {
    ControlFeedback feedback;
    Actuation actuation;
};

class Controller {
public:
    explicit Controller(VehicleConfig vehicle);
    ControlResult step(const ControlInput &in);

private:
    void stop(bool center, uint32_t now);
    void resetEffort();
    float steeringEffort(float target, float angle, float rate, float dt);
    float driveEffort(float target, uint32_t now, float dt);
    void measureSpeed(uint32_t nowUs, int32_t driveTicks);

    const VehicleConfig config;
    const bool steeringGeometryValid;
    const bool calibrated;
    const float leftLimit, rightLimit;
    Mode mode = Mode::estop;
    RcMode lastRcMode = RcMode::unknown;
    bool armPrimed = false, manualSelected = false;
    bool senseWasLive = false, powerReady = false, bypass = false, centering = false;
    bool haveAngle = false, stallTracking = false, stalled = false, sampledSpeed = false;
    uint32_t senseRaisedUs = 0, centerStartedUs = 0, lastStepUs = 0;
    uint32_t stallStartedUs = 0, speedSampleUs = 0, stoppedAtUs = 0;
    int32_t previousTicks = 0;
    int direction = 0, stallDirection = 0;
    float integral = 0, lastAngle = 0, stallAngle = 0, throttle = 0, speed = 0;
    uint16_t latchedFaults = 0;
};

} // namespace mitt
