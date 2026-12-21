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

void overspeedWithinOneTickEasesOff() {
    // Vehicle 3's drive on 2026-12-21: 5 m per 279 ticks, so the 80 ms window reads in
    // 0.22 m/s steps and a car near its 0.6 m/s limit reads 0.45 or 0.67 m/s. On 0.67
    // readings at full stick the drive eases off, but never into neutral, which brakes: that
    // stopped the car every 0.5 s. One step past the limit is a real overspeed and still cuts.
    auto config = testConfig();
    config.drive.metersPerTick = 5.0f / 279.0f;
    config.drive.speedLimitMps = 0.6f;
    config.drive.effortUsPerMps = 200;
    config.drive.slewUsPerSecond = 400;
    config.drive.maxEffortUs = 180;
    Rig rig(config);
    assert(rig.arm().feedback.mode == Mode::manual);
    rig.input.board.rc.throttle = 1.0f; // full stick: 0.6 m/s, 120 us

    // One speed window: 16 control periods (80 ms), its ticks counted at the end. Every
    // period stays at least `lowest` us above neutral. Returns the last drive pulse.
    auto window = [&rig](int32_t ticks, int lowest) {
        ControlResult out{};
        for (int i = 0; i < 16; ++i) {
            if (i == 15) rig.input.board.driveTicks += ticks;
            out = rig.step();
            assert(out.actuation.drivePulseUs >= neutralUs + lowest);
        }
        return out.actuation.drivePulseUs;
    };
    for (int i = 0; i < 3; ++i) window(2, 0); // 0.42-0.45 m/s while ramping up
    assert(window(2, 0) == neutralUs + 120);
    assert(window(3, 100) == neutralUs + 118); // 0.67 m/s: eases off, no cut
    // Held at 0.67: down to the effort for one step below the limit, (0.6 - 0.224) * 200 us,
    // and no lower, so the drive stays out of the driver's dead band.
    for (int i = 0; i < 3; ++i) window(3, 75);
    assert(window(3, 75) == neutralUs + 75);
    for (int i = 0; i < 2; ++i) window(2, 75);
    assert(window(2, 75) == neutralUs + 120);  // back to full stick
    assert(window(4, 0) == neutralUs);         // 0.90 m/s, past one step: cut
    assert(rig.step().feedback.mode == Mode::manual);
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

void angleAlwaysOkIgnoresSteeringFaults() {
    auto config = testConfig();
    config.steering.angleAlwaysOk = true;
    constexpr uint16_t steeringFaults = encoder | atLimit | stall;

    // Arms and stays armed with no angle reading at all, reported as NaN.
    Rig rig(config);
    rig.input.board.angleValid = false;
    rig.input.board.rawAngle = 0;
    const auto armed = rig.arm();
    assert(armed.feedback.mode == Mode::manual && armed.actuation.relayEnabled);
    assert(!(armed.feedback.faults & steeringFaults));
    assert(std::isnan(armed.feedback.steeringRad));

    // A valid reading is still reported. Out of range or at the end: no fault either.
    rig.input.board.angleValid = true;
    rig.input.board.rawAngle = 2100;
    assert(std::abs(rig.step().feedback.steeringRad - 0.1f) < 1e-4f);
    const uint16_t edgeAndBeyond[] = {2400, 3000};
    for (const uint16_t raw : edgeAndBeyond) {
        rig.input.board.rawAngle = raw;
        const auto out = rig.step();
        assert(out.feedback.mode == Mode::manual && !(out.feedback.faults & steeringFaults));
    }

    // Effort against an angle that never moves: no stall, and drive is not cut.
    rig.input.board.rawAngle = 2000;
    rig.autonomous(0.25f, 0.5f);
    ControlResult out{};
    for (int i = 0; i < 140; ++i) {
        rig.input.command.receivedUs = rig.input.nowUs;
        out = rig.step();
    }
    assert(out.feedback.mode == Mode::autonomous);
    assert(out.actuation.steeringPulseUs > neutralUs && out.actuation.drivePulseUs > neutralUs);
    assert(!(out.feedback.faults & steeringFaults));
}

void effortCommandPassesThrough() {
    auto config = testConfig(); // maxEffortUs 150, polarity 1
    config.steering.effortCommand = true;
    constexpr uint16_t steeringFaults = encoder | atLimit | stall;

    // No angle sensor needed, and none implied by angleAlwaysOk being left false.
    Rig rig(config);
    rig.input.board.angleValid = false;
    const auto armed = rig.arm();
    assert(armed.feedback.mode == Mode::manual && armed.actuation.relayEnabled);
    assert(armed.actuation.steeringPulseUs == neutralUs);
    assert(!(armed.feedback.faults & steeringFaults));
    assert(std::isnan(armed.feedback.steeringSetpointRad));

    // Manual: the stick is the effort.
    rig.input.board.rc.steering = 1.0f;
    assert(rig.step().actuation.steeringPulseUs == neutralUs + 150);
    rig.input.board.rc.steering = -1.0f;
    assert(rig.step().actuation.steeringPulseUs == neutralUs - 150);
    rig.input.board.rc.steering = 0;
    assert(rig.step().actuation.steeringPulseUs == neutralUs);

    // Autonomous: the command's steering field is normalized effort, clamped to -1..1.
    auto out = rig.autonomous(0.5f, 0.5f);
    assert(out.feedback.mode == Mode::autonomous && out.actuation.steeringPulseUs == neutralUs + 75);
    rig.input.command = {-3.0f, 0.5f, rig.input.nowUs, true};
    for (int i = 0; i < 140; ++i) { // well past the stall timeout, against an angle that never moves
        rig.input.command.receivedUs = rig.input.nowUs;
        out = rig.step();
    }
    assert(out.feedback.mode == Mode::autonomous);
    assert(out.actuation.steeringPulseUs == neutralUs - 150 && out.actuation.drivePulseUs > neutralUs);
    assert(!(out.feedback.faults & steeringFaults));

    // Polarity maps the laptop's left-positive effort onto the driver. The RC stick
    // is passed through like the MUX's direct path, whatever the polarity.
    config.steering.polarity = -1;
    Rig reversed(config);
    reversed.input.board.angleValid = false;
    assert(reversed.arm().feedback.mode == Mode::manual);
    reversed.input.board.rc.steering = 1.0f;
    assert(reversed.step().actuation.steeringPulseUs == neutralUs + 150);
    reversed.input.board.rc.steering = -1.0f;
    assert(reversed.step().actuation.steeringPulseUs == neutralUs - 150);
    reversed.input.board.rc.steering = 0;
    reversed.step();
    const auto reversedAuto = reversed.autonomous(0.5f, 0.5f);
    assert(reversedAuto.feedback.mode == Mode::autonomous);
    assert(reversedAuto.actuation.steeringPulseUs == neutralUs - 75);

    // Stale command: the relay drops at once. There is no angle to center on, even if the
    // untrusted sensor reads far off center.
    rig.input.board.rawAngle = 2300;
    const auto stale = rig.step(commandTimeoutUs + controlPeriodUs);
    neutral(stale);
    assert(stale.feedback.faults & staleCommand);
}
} // namespace

int main() {
    startsDisarmed();
    physicalStopAndFaults();
    commandTimeoutAndOverride();
    hardwareBypassAndRcLoss();
    effortLimitsAndReverse();
    overspeedCutsDriveWithZeroTarget();
    overspeedWithinOneTickEasesOff();
    rejectsImpossibleSteeringScale();
    finiteGainsKeepSteeringEffortBounded();
    counterRollover();
    lowSpeedTickIntervalAndZeroDecay();
    angleAlwaysOkIgnoresSteeringFaults();
    effortCommandPassesThrough();
}
