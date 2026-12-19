#include "calibration_loader.hpp"
#include "vehicle_config.hpp"
#include <EEPROM.h>

namespace mitt {

CalibrationBootInfo readCalibrationStorage() {
    CalibrationBootInfo info{};

    constexpr int address = 0;

    if (EEPROM.length() <
        address + sizeof(mitt_cal::CalibrationRecord)) {
        return info;
    }

    EEPROM.get(address, info.record);

    if (!mitt_cal::validateCalibration(
            info.record, vehicleNumber)) {
        return info;
    }

    info.steering = mitt_cal::computeSteeringCal(
        info.record.leftRaw,
        info.record.centerRaw,
        info.record.rightRaw,
        info.record.leftDeg,
        info.record.rightDeg);

    info.valid = info.steering.ok;

    // Version 1 records contain development data only.
    info.actuationApproved = false;

    return info;
}

} // namespace mitt
