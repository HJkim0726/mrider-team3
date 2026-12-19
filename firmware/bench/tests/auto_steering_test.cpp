#include "auto_steering.hpp"
#include <cassert>
#include <cstdio>

using namespace mitt_cal;

SweepInput healthyInput() {
    SweepInput in{};

    in.raw = 3618;
    in.sensorValid = true;
    in.rcFresh = true;
    in.senseLive = true;
    in.master = true;
    in.autoEnabled = true;
    in.throttleNeutral = true;

    return in;
}

int main() {
    const auto record = developmentCalibration();

    AutoSteering controller;
    auto in = healthyInput();

    assert(controller.start(record, 0));

    // Virtual motor and sensor feedback loop.
    for (unsigned i = 0;
         i < 20000 && controller.active(); ++i) {

        in.nowMs += 10;

        const auto out = controller.update(in);

        assert(!out.relayEnabled);
        assert(out.simulatedPulseUs >= 1420);
        assert(out.simulatedPulseUs <= 1580);

        const int effort =
            out.simulatedPulseUs - 1500;

        int movement = effort / 8;

        if (movement == 0 && effort != 0)
            movement = effort > 0 ? 1 : -1;

        in.raw = static_cast<uint16_t>(
            static_cast<int>(in.raw) + movement);
    }

    assert(controller.state() == SweepState::Done);
    assert(controller.cycle() == 3);
    assert(std::abs(static_cast<int>(in.raw) - 3618) <= 3);

    std::puts("PASS: automatic steering 3 cycles");
    std::puts("PASS: output limits and center return");

    for (int fault = 0; fault < 8; ++fault) {
        in = healthyInput();

        assert(controller.start(record, 0));

        switch (fault) {
            case 0: in.sensorValid = false; break;
            case 1: in.rcFresh = false; break;
            case 2: in.senseLive = false; break;
            case 3: in.master = false; break;
            case 4: in.autoEnabled = false; break;
            case 5: in.throttleNeutral = false; break;
            case 6: in.raw = 3800; break;
            case 7: in.nowMs = 9000; break;
        }

        auto out = controller.update(in);

        assert(out.state == SweepState::Fault);
        assert(out.simulatedPulseUs == 1500);
        assert(!out.relayEnabled);

        std::printf("PASS: %s\n", out.fault);

        // Healthy inputs alone cannot restart a failed run.
        in = healthyInput();
        out = controller.update(in);

        assert(out.state == SweepState::Fault);
        assert(out.simulatedPulseUs == 1500);
    }

    std::puts("PASS: no automatic restart");

    auto invalid = record;
    invalid.crc ^= 1;

    assert(!controller.start(invalid, 0));

    std::puts("PASS: invalid calibration rejection");
    std::puts("ALL AUTO STEERING TESTS PASSED");
}
