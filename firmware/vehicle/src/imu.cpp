#include "imu.hpp"

#include <Arduino.h>
#include <Wire.h>
#include <sh2.h>
#include <sh2_SensorValue.h>
#include <sh2_err.h>

#include <algorithm>
#include <cmath>

namespace mitt {
namespace {
constexpr uint32_t retryUs = 2000000, reportUs = 10000, freshUs = 30000;
constexpr unsigned headerSize = 4, wireChunk = 128;
ImuSample pending;
uint32_t receivedAt[3]{};
uint8_t updated = 0, address = 0;
uint32_t lastSampleAt = 0, nextTry = 0;
bool connected = false, reset = false;

bool readBytes(uint8_t *buffer, uint8_t size) {
    if (Wire1.requestFrom(address, size) != size || Wire1.available() != size) return false;
    for (unsigned i = 0; i < size; ++i) buffer[i] = Wire1.read();
    return true;
}

int readPacket(sh2_Hal_t *, uint8_t *buffer, unsigned capacity, uint32_t *time) {
    uint8_t chunk[wireChunk];
    *time = micros();
    if (!readBytes(chunk, headerSize)) return 0;
    const unsigned size = (unsigned(chunk[1] & 0x7f) << 8) | chunk[0];
    if (size < headerSize || size > capacity) return 0;

    // Each I²C continuation repeats the SHTP header.
    unsigned copied = 0;
    while (copied < size) {
        const unsigned skip = copied ? headerSize : 0;
        const unsigned count = std::min(wireChunk - skip, size - copied);
        if (!readBytes(chunk, count + skip)) return 0;
        std::copy_n(chunk + skip, count, buffer + copied);
        copied += count;
    }
    return size;
}

int writePacket(sh2_Hal_t *, uint8_t *buffer, unsigned size) {
    if (size > wireChunk) return -1;
    Wire1.beginTransmission(address);
    const unsigned written = Wire1.write(buffer, size);
    const auto status = Wire1.endTransmission();
    return status == 0 && written == size ? int(size) : -1;
}

sh2_Hal_t hal{
    [](sh2_Hal_t *) { return 0; }, [](sh2_Hal_t *) {},
    readPacket, writePacket, [](sh2_Hal_t *) { return micros(); }
};

bool enableReports() {
    sh2_SensorConfig_t settings{};
    settings.reportInterval_us = reportUs;
    return sh2_setSensorConfig(SH2_ROTATION_VECTOR, &settings) == SH2_OK &&
           sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &settings) == SH2_OK &&
           sh2_setSensorConfig(SH2_LINEAR_ACCELERATION, &settings) == SH2_OK;
}

void onReset(void *, sh2_AsyncEvent_t *event) {
    if (event->eventId == SH2_RESET) reset = true;
}

void onReport(void *, sh2_SensorEvent_t *event) {
    sh2_SensorValue_t value;
    if (sh2_decodeSensorEvent(&value, event) != SH2_OK) return;
    unsigned report;
    switch (value.sensorId) {
        case SH2_ROTATION_VECTOR: {
            const auto &q = value.un.rotationVector;
            pending.orientation[0] = q.i;
            pending.orientation[1] = q.j;
            pending.orientation[2] = q.k;
            pending.orientation[3] = q.real;
            report = 0;
            break;
        }
        case SH2_GYROSCOPE_CALIBRATED: {
            const auto &gyro = value.un.gyroscope;
            pending.angularVelocity[0] = gyro.x;
            pending.angularVelocity[1] = gyro.y;
            pending.angularVelocity[2] = gyro.z;
            report = 1;
            break;
        }
        case SH2_LINEAR_ACCELERATION: {
            const auto &accel = value.un.linearAcceleration;
            pending.acceleration[0] = accel.x;
            pending.acceleration[1] = accel.y;
            pending.acceleration[2] = accel.z;
            report = 2;
            break;
        }
        default:
            return;
    }
    receivedAt[report] = value.timestamp;
    updated |= 1u << report;
}

void disconnect() {
    sh2_close();
    connected = reset = false;
    address = updated = 0;
    nextTry = micros() + retryUs;
}

void connect(uint32_t now) {
    if (int32_t(now - nextTry) < 0) return;
    if (!address) {
        Wire1.begin();
        Wire1.setClock(400000);
        for (uint8_t probe : {0x4a, 0x4b}) {
            Wire1.beginTransmission(probe);
            if (Wire1.endTransmission() != 0) continue;
            address = probe;
            uint8_t resetPacket[] = {5, 0, 1, 0, 1}; // SHTP soft reset
            if (writePacket(nullptr, resetPacket, sizeof(resetPacket)) > 0) {
                nextTry = micros() + 300000;
                return;
            }
            address = 0;
        }
        nextTry = micros() + retryUs;
        return;
    }

    if (sh2_open(&hal, onReset, nullptr) != SH2_OK) {
        address = 0;
        nextTry = micros() + retryUs;
        return;
    }
    if (sh2_setSensorCallback(onReport, nullptr) != SH2_OK || !enableReports()) {
        disconnect();
        return;
    }
    connected = true;
    reset = false;
    lastSampleAt = micros();
}

bool finite3(const float (&v)[3]) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
} // namespace

bool pollImu(ImuSample &sample) {
    if (!connected) {
        connect(micros());
        return false;
    }
    sh2_service();
    if (reset) {
        reset = false;
        updated = 0;
        if (!enableReports()) disconnect();
        return false;
    }

    const uint32_t now = micros();
    if (now - lastSampleAt >= retryUs) {
        disconnect();
        return false;
    }
    if (updated != 0x07) return false;
    for (unsigned i = 0; i < 3; ++i) {
        if (now - receivedAt[i] > freshUs) updated &= ~(1u << i);
    }
    if (updated != 0x07) return false;
    updated = 0;

    float norm = 0;
    for (float value : pending.orientation) norm += value * value;
    if (!std::isfinite(norm) || norm < 0.5f || norm > 1.5f ||
        !finite3(pending.angularVelocity) || !finite3(pending.acceleration)) return false;
    norm = std::sqrt(norm);
    for (float &value : pending.orientation) value /= norm;
    pending.measuredUs = receivedAt[0];
    lastSampleAt = now;
    sample = pending;
    return true;
}

} // namespace mitt
