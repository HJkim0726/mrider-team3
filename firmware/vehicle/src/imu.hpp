#pragma once

#include <cstdint>

namespace mitt {

struct ImuSample {
    float orientation[4]{};
    float angularVelocity[3]{};
    float acceleration[3]{};
    uint32_t measuredUs = 0;
};

bool pollImu(ImuSample &sample);

} // namespace mitt
