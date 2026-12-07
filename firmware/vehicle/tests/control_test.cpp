#include "control.hpp"

#include <cassert>
#include <cmath>
#include <limits>

using namespace mitt;

namespace {
VehicleConfig testConfig() {
    VehicleConfig c;
    c.steering.lowCount = 1600;
    c.steering.centerCount = 2000;
    c.steering.highCount = 2400;
    c.steering.radiansPerCount = 0.001f;
    c.drive.metersPerTick = 0.001f;
    c.steering.kp = 400;
    c.drive.speedLimitMps = 0.8f;
    c.drive.effortUsPerMps = 120;
    c.drive.slewUsPerSecond = 1200;
    c.steering.maxEffortUs = 150;
    c.drive.maxEffortUs = 150;
    c.steering.polarity = c.drive.polarity = 1;
    c.receiverFailsafeVerified = true;
    return c;
}

struct Rig {
    Controller controller;
    ControlInput input{0, true, boardAtCenter(), {}};

    static BoardSample boardAtCenter() {
        BoardSample sample;
        sample.senseLive = true;
        sample.angleValid = true;
        sample.rawAngle = 2000;
        sample.rc = {0, 0, RcMode::kill, Mux::master, true};
        return sample;
    }

    explicit Rig(VehicleConfig c = testConfig()) : controller(c) {}

    ControlResult step(uint32_t delta = controlPeriodUs) {
        input.nowUs += delta;
        return controller.step(input);
    }

    ControlResult arm() {
        input.board.rc.mode = RcMode::kill;
        step();
        step(1000000);
        input.board.rc.mode = RcMode::manual;
        return step();
    }

    ControlResult autonomous(float steering = 0.2f, float speed = 0.5f) {
        input.command = {steering, speed, input.nowUs, true};
        input.board.rc.mode = RcMode::autonomous;
        return step();
    }
};

void neutral(const ControlResult &out) {
    assert(out.feedback.mode == Mode::estop && !out.actuation.relayEnabled);
    assert(out.actuation.steeringPulseUs == neutralUs && out.actuation.drivePulseUs == neutralUs);
}

void startsDisarmed() {
    Rig uncalibrated(VehicleConfig{});
    const auto out = uncalibrated.arm();
    neutral(out);
    assert(out.feedback.faults & calibrationMissing);

    auto config = testConfig();
    config.receiverFailsafeVerified = false;
    Rig unverified(config);
    neutral(unverified.arm());

    Rig rig;
    neutral(rig.step());
    rig.input.board.rc.mode = RcMode::manual;
    neutral(rig.step(900000));
    neutral(rig.step(200000)); // arm during holdoff was discarded
    assert(rig.arm().feedback.mode == Mode::manual);
}

void physicalStopAndFaults() {
    Rig rig;
    assert(rig.arm().actuation.relayEnabled);
    rig.input.board.rawAngle = 2200;
    assert(rig.autonomous().actuation.drivePulseUs > neutralUs);
    rig.input.board.senseLive = false;
    const auto stopped = rig.step();
    neutral(stopped);
    assert(stopped.feedback.faults & estopInput);
    rig.input.board.senseLive = true;
    rig.input.board.rc.mode = RcMode::manual;
    neutral(rig.step());
    neutral(rig.step(1100000));

    assert(rig.arm().feedback.mode == Mode::manual);
    rig.input.board.angleValid = false;
    const auto sensorFault = rig.step();
    neutral(sensorFault);
    assert(sensorFault.feedback.faults & encoder && std::isnan(sensorFault.feedback.steeringRad));

    rig.input.board.angleValid = true;
    assert(rig.arm().feedback.mode == Mode::manual);
    rig.input.timingOk = false;
    const auto timingFault = rig.step();
    neutral(timingFault);
    assert(timingFault.feedback.faults & controlTiming);
}

void commandTimeoutAndOverride() {
    Rig rig;
    assert(rig.arm().feedback.mode == Mode::manual);
    rig.input.board.rawAngle = 2200;
    assert(rig.autonomous().feedback.mode == Mode::autonomous);
    rig.input.board.rc.steering = -0.3f;
    assert(rig.step().feedback.mode == Mode::manual);
    rig.input.board.rc.steering = 0;
    assert(rig.step().feedback.mode == Mode::manual); // requires a fresh mode switch
    rig.input.board.rc.mode = RcMode::manual;
    rig.step();
    assert(rig.autonomous().feedback.mode == Mode::autonomous);

    const auto stale = rig.step(commandTimeoutUs);
    assert(stale.feedback.mode == Mode::estop && stale.actuation.relayEnabled && (stale.feedback.faults & staleCommand));
    assert(stale.actuation.drivePulseUs == neutralUs && stale.actuation.steeringPulseUs < neutralUs);
    neutral(rig.step(700000));
    rig.input.command = {0, 0, rig.input.nowUs, true};
    neutral(rig.step());

    assert(rig.arm().actuation.relayEnabled);
    assert(rig.autonomous().feedback.mode == Mode::autonomous);
    rig.input.command.steeringRad = std::numeric_limits<float>::quiet_NaN();
    rig.input.board.rawAngle = 2000;
    neutral(rig.step());
}

void hardwareBypassAndRcLoss() {
    Rig rig;
    rig.input.board.rc.mux = Mux::slave;
    neutral(rig.arm());
    rig.input.board.rc.mux = Mux::master;
    assert(rig.arm().actuation.relayEnabled);
    rig.input.board.rc.mux = Mux::slave;
    const auto bypass = rig.step();
    assert(bypass.feedback.mode == Mode::estop && bypass.actuation.relayEnabled);
    assert(bypass.actuation.steeringPulseUs == neutralUs && bypass.actuation.drivePulseUs == neutralUs);
    rig.input.board.rc.mux = Mux::master;
    neutral(rig.step());
    assert(rig.arm().actuation.relayEnabled);
    rig.input.board.rc.fresh = false;
    const auto lost = rig.step();
    neutral(lost);
    assert(lost.feedback.faults & rcLoss);
}

void effortLimitsAndReverse() {
    Rig rig;
    assert(rig.arm().actuation.relayEnabled);
    rig.input.board.rawAngle = 2400;
    auto limit = rig.autonomous(1);
    assert(limit.feedback.faults & atLimit);
    assert(limit.actuation.steeringPulseUs <= neutralUs && limit.feedback.steeringSetpointRad <= maxSteeringRad);
    rig.input.board.rawAngle = 2000;
    rig.input.command.steeringRad = 0;
    assert(rig.step().actuation.drivePulseUs > neutralUs);
    rig.input.command.speedMps = -0.5f;
    assert(rig.step().actuation.drivePulseUs >= neutralUs);
    for (int i = 0; i < 35; ++i) assert(rig.step().actuation.drivePulseUs >= neutralUs);
    for (int i = 0; i < 30; ++i) limit = rig.step();
    assert(limit.actuation.drivePulseUs < neutralUs);

    rig.input.command.steeringRad = 0.25f;
    for (int i = 0; i < 70; ++i) {
        rig.input.command.receivedUs = rig.input.nowUs;
        limit = rig.step();
    }
    assert(limit.feedback.faults & stall);
    assert(limit.actuation.steeringPulseUs == neutralUs && limit.actuation.drivePulseUs == neutralUs);
    rig.input.command.steeringRad = -0.25f;
    assert(rig.step().actuation.steeringPulseUs < neutralUs);
}

void overspeedCutsDriveWithZeroTarget() {
    Rig rig;
    assert(rig.arm().actuation.relayEnabled);
    rig.autonomous(0, 0.5f);
    for (int i = 0; i < 13; ++i) {
        assert(rig.step().actuation.drivePulseUs > neutralUs);
    }
    rig.input.board.driveTicks = 100;
    rig.input.command.speedMps = 0;
    const auto out = rig.step();
    assert(out.feedback.wheelSpeedMps > testConfig().drive.speedLimitMps);
    assert(out.actuation.drivePulseUs == neutralUs);
}

void rejectsImpossibleSteeringScale() {
    auto config = testConfig();
    config.steering.radiansPerCount = std::numeric_limits<float>::max();
    config.steering.polarity = -1;
    Rig rig(config);
    const auto out = rig.arm();
    neutral(out);
    assert(out.feedback.faults & calibrationMissing);
    rig.input.board.rawAngle = 2001;
    rig.input.board.rc.steering = 0.5f;
    const auto next = rig.step();
    neutral(next);
    assert(std::isnan(next.feedback.steeringRad));
}

void finiteGainsKeepSteeringEffortBounded() {
    auto config = testConfig();
    config.steering.radiansPerCount = 0.0065f;
    config.steering.kp = config.steering.kd = std::numeric_limits<float>::max();
    config.steering.polarity = -1;
    Rig rig(config);
    assert(rig.arm().actuation.relayEnabled);
    rig.input.board.rc.steering = 1;
    rig.input.board.rawAngle = 1700;
    rig.step();
    rig.input.board.rawAngle = 1800;
    const auto out = rig.step();
    assert(out.actuation.steeringPulseUs == neutralUs); // suppress outward effort at the limit
}

void counterRollover() {
    Rig rig;
    rig.input.nowUs = UINT32_MAX - 500000;
    rig.input.board.driveTicks = INT32_MAX - 2;
    assert(rig.arm().actuation.relayEnabled); // sense holdoff spans the clock wrap
    rig.input.board.driveTicks = INT32_MIN + 2;
    const auto out = rig.step(75000);
    assert(std::abs(out.feedback.wheelSpeedMps - 0.0625f) < 0.00001f);
}

void lowSpeedTickIntervalAndZeroDecay() {
    auto config = testConfig();
    config.drive.metersPerTick = 0.017f; // 36 cnt/rev on 0.0975 m wheel
    Rig rig(config);
    assert(rig.arm().actuation.relayEnabled);

    // 1 tick every 115 ms -> ~0.1478 m/s (slower than 80 ms window, must not drop to 0)
    for (int cycle = 0; cycle < 3; ++cycle) {
        for (int i = 0; i < 22; ++i) rig.step(5000); // 110 ms elapsed without tick
        rig.input.board.driveTicks += 1;
        const auto out = rig.step(5000); // 115 ms total since previous tick
        const float expected = 0.017f / 0.115f;
        assert(std::abs(out.feedback.wheelSpeedMps - expected) < 0.01f);
    }

    // Wheel stops: decays smoothly and reaches exact 0.0 by 400 ms.
    ControlResult stopped{};
    for (int i = 0; i < 85; ++i) stopped = rig.step(5000);
    assert(stopped.feedback.wheelSpeedMps == 0.0f);
}
} // namespace

int main() {
    startsDisarmed();
    physicalStopAndFaults();
    commandTimeoutAndOverride();
    hardwareBypassAndRcLoss();
    effortLimitsAndReverse();
    overspeedCutsDriveWithZeroTarget();
    rejectsImpossibleSteeringScale();
    finiteGainsKeepSteeringEffortBounded();
    counterRollover();
    lowSpeedTickIntervalAndZeroDecay();
}
