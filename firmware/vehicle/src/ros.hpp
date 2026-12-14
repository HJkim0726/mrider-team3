#pragma once

#include "control.hpp"
#include "imu.hpp"

namespace mitt {

void startRos();
Command pollRos(const ControlFeedback &feedback, uint32_t measuredUs);
void publishImu(const ImuSample &sample);

} // namespace mitt
