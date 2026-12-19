#include "steering_auto_cal.hpp"
#include <cassert>
#include <cstdio>

using namespace mitt_cal;

int main() {
    SteeringAutoCal cal;

    assert(cal.state() == AutoCalState::Idle);

    cal.start(20.0f, 20.0f);

    for (unsigned i = 0; i < 3; ++i) {
        assert(cal.state() == AutoCalState::Left);
        cal.capture(3480 + i, true);

        assert(cal.state() == AutoCalState::Center);
        cal.capture(3610 + i, true);

        assert(cal.state() == AutoCalState::Right);
        cal.capture(3740 + i, true);

        assert(cal.state() == AutoCalState::ReturnCenter);
        cal.capture(3610 + i, true);
    }

    assert(cal.state() == AutoCalState::Done);
    assert(cal.result().ok);
    assert(cal.result().lowCount == 3481);
    assert(cal.result().centerCount == 3611);
    assert(cal.result().highCount == 3741);

    std::puts("PASS: automatic calibration sequence");

    cal.start(20.0f, 20.0f);
    cal.capture(3480, false);

    assert(cal.state() == AutoCalState::Failed);
    assert(!cal.result().ok);

    std::puts("PASS: invalid sensor rejection");

    cal.start(20.0f, 20.0f);
    cal.abort();

    assert(cal.state() == AutoCalState::Failed);
    assert(!cal.result().ok);

    std::puts("PASS: calibration abort");

    cal.start(20.0f, 20.0f);
    cal.capture(3480, true);
    cal.capture(3610, true);
    cal.capture(3740, true);
    cal.capture(3650, true);

    assert(cal.state() == AutoCalState::Failed);
    assert(!cal.result().ok);

    std::puts("PASS: center return validation");

    cal.start(20.0f, 20.0f);
    cal.capture(5000, true);

    assert(cal.state() == AutoCalState::Failed);

    std::puts("PASS: invalid raw count rejection");
    std::puts("ALL AUTO CALIBRATION TESTS PASSED");
}
