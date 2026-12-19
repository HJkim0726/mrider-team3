#include "board.hpp"
#include "imu.hpp"
#include "ros.hpp"
#include "vehicle_config.hpp"
#include "calibration_loader.hpp"

#include <Arduino.h>

namespace {
mitt::Controller controller(mitt::vehicleConfig);
IntervalTimer controlTimer;
mitt::CalibrationBootInfo calibrationBoot;

mitt::Command latestCommand;
struct FeedbackSnapshot {
    mitt::ControlFeedback data;
    uint32_t measuredUs = 0;
    uint32_t generation = 0;
};
FeedbackSnapshot feedback;

void controlTick() {
    const uint32_t now = micros();
    const bool onTime = !feedback.generation || now - feedback.measuredUs <= 7500;
    const auto result = controller.step({now, onTime, mitt::readBoard(now), latestCommand});
    mitt::applyOutputs(result.actuation);
    feedback = {result.feedback, now, feedback.generation + 1};
}

} // namespace

void setup() {
    mitt::startBoard();
    calibrationBoot = mitt::readCalibrationStorage();
    // Lower priority than Serial3 (64) so the i-BUS UART can preempt the ~0.9 ms AS5600 reads
    // here (at equal priority its 4-byte FIFO overran); still higher than the 128 default.
    controlTimer.priority(96);
    controlTimer.begin(controlTick, mitt::controlPeriodUs);
    mitt::startRos();
}

void loop() {
    static uint32_t acknowledged = 0;
    noInterrupts();
    const FeedbackSnapshot snapshot = feedback;
    if (snapshot.generation != acknowledged) {
        acknowledged = snapshot.generation;
        mitt::feedWatchdog();
    }
    interrupts();

    const auto command = mitt::pollRos(snapshot.data, snapshot.measuredUs);
    noInterrupts();
    latestCommand = command;
    interrupts();

    mitt::ImuSample sample;
    if (mitt::pollImu(sample)) mitt::publishImu(sample);
}
