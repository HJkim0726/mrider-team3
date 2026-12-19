#pragma once

#include "../../common/cal_storage.hpp"

namespace mitt {

struct CalibrationBootInfo {
    bool valid = false;
    bool actuationApproved = false;
    mitt_cal::CalibrationRecord record{};
    mitt_cal::SteeringCalResult steering{};
};

CalibrationBootInfo readCalibrationStorage();

} // namespace mitt
