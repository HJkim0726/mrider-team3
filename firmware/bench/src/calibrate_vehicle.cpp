// Copyright 2026 MITT / MRider Team 3
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Interactive vehicle calibration wizard for MRider Teensy 4.1.
// Guides the operator step by step through:
//   1. Sensor health check (AS5600 Wire, BNO085 Wire1, SENSE, QuadEncoder, i-BUS)
//   2. Steering AS5600 center / left / right sweep (no-wrap check + radiansPerCount)
//   3. Drive encoder rollout (encoderReverse + metersPerTick)
//   4. RC i-BUS & TX-OFF failsafe verification (receiverFailsafeVerified)
//   5. Optional wheels-off polarity & open-loop effort probe (explicit ARM required)
//   6. Printing a ready-to-paste VehicleConfig C++ snippet for firmware/vehicle/src/vehicle_config.hpp
//
// Pin assignment follows docs/build/04-firmware.md verbatim.

#include "cal_math.hpp"
#include "steering_auto_cal.hpp"
#include "cal_storage.hpp"
#include "auto_steering.hpp"
#include <EEPROM.h>

#include <Arduino.h>
#include <QuadEncoder.h>
#include <Servo.h>
#include <Wire.h>

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace {

constexpr int kPinPwmSteer = 2;
constexpr int kPinPwmDrive = 3;
constexpr int kPinSense = 20;
constexpr int kPinRelay = 21;
constexpr int kNeutralUs = 1500;
constexpr int kProbeDeltaUs = 120;
constexpr uint32_t kI2cHz = 100000;
constexpr uint8_t kAs5600Addr = 0x36;
constexpr uint32_t kIbusBaud = 115200;
constexpr uint32_t kIbusTimeoutUs = 100000;

QuadEncoder enc(1, 0, 1, 0);
Servo steerServo;
Servo driveServo;

struct IbusReader {
  uint8_t frame[32]{};
  unsigned used = 0;
  uint32_t lastByteUs = 0;
  uint32_t lastValidUs = 0;
  uint16_t ch[6]{};
  bool valid = false;

  void poll() {
    while (Serial3.available()) {
      const uint32_t now = micros();
      const uint8_t b = static_cast<uint8_t>(Serial3.read());
      if (used && now - lastByteUs > 10000) used = 0;
      lastByteUs = now;
      if (used == 0 && b != 0x20) continue;
      if (used == 1 && b != 0x40) {
        used = (b == 0x20) ? 1 : 0;
        continue;
      }
      frame[used++] = b;
      if (used != sizeof(frame)) continue;
      used = 0;
      uint16_t csum = 0xFFFF;
      for (unsigned i = 0; i < 30; ++i) csum -= frame[i];
      const uint16_t got = static_cast<uint16_t>(frame[30]) |
                           (static_cast<uint16_t>(frame[31]) << 8);
      if (csum != got) continue;
      uint16_t candidate[6]{};
      bool plausible = true;

      for (unsigned i = 0; i < 6; ++i) {
        // Channel values are 12 bits. 18-channel i-BUS receivers pack channels
        // 15-18 into the top nibble of each word.
        candidate[i] =
            (static_cast<uint16_t>(frame[2 + i * 2]) |
             (static_cast<uint16_t>(frame[3 + i * 2]) << 8)) & 0x0FFF;

        if (candidate[i] < 900 || candidate[i] > 2100) {
          plausible = false;
        }
      }

      if (!plausible) {
        valid = false;
        static uint32_t rejected = 0;
        ++rejected;

        if (rejected == 1 || rejected % 100 == 0) {
          Serial.printf("INVALID FRAME #%lu HEX: ",
                        (unsigned long)rejected);

          for (unsigned i = 0; i < 32; ++i) {
            Serial.printf("%02X ", (unsigned)frame[i]);
          }

          Serial.println();
        }

        continue;
      }

      for (unsigned i = 0; i < 6; ++i) {
        ch[i] = candidate[i];
      }

      lastValidUs = now;
      valid = true;
    }
  }

  bool fresh() const {
    return valid && (micros() - lastValidUs < kIbusTimeoutUs);
  }
};

IbusReader ibus;

struct CalibrationState {
  int vehicleNumber = 3;
  float leftDeg = 0.0f;
  float rightDeg = 0.0f;
  mitt_cal::SteeringCalResult steering{};
  mitt_cal::RolloutCalResult rollout{};
  bool failsafeVerified = false;
  int steeringPolarity = 0;
  int drivePolarity = 0;
  float effortUsPerMps = 0.0f;
};

CalibrationState cal;

void safeStop() {
  digitalWriteFast(kPinRelay, LOW);
  steerServo.writeMicroseconds(kNeutralUs);
  driveServo.writeMicroseconds(kNeutralUs);
}

// Diagnostic-only calibration request detector.
// Never enables the relay or commands motor movement.
// Dry-run only: synthetic samples, no actuator output.
// Never copies simulated results into the vehicle calibration.
void startSteeringSimulation();

void runAutoCalibrationDryRun() {
  safeStop();

  mitt_cal::SteeringAutoCal simulation;
  simulation.start(20.0f, 20.0f);

  Serial.println("AUTO CAL: DRY RUN START");

  for (unsigned i = 0; i < 3; ++i) {
    const uint16_t left = 3480 + i;
    const uint16_t center = 3610 + i;
    const uint16_t right = 3740 + i;

    Serial.printf("AUTO CAL: cycle %u/3\n", i + 1);

    simulation.capture(left, true);
    Serial.printf("  SIM LEFT: %u\n", left);

    simulation.capture(center, true);
    Serial.printf("  SIM CENTER: %u\n", center);

    simulation.capture(right, true);
    Serial.printf("  SIM RIGHT: %u\n", right);

    simulation.capture(center, true);
    Serial.printf("  SIM RETURN CENTER: %u\n", center);
  }

  const auto & result = simulation.result();

  if (result.ok) {
    Serial.println("AUTO CAL: SIMULATION PASS");
    Serial.printf(
        "  low=%u center=%u high=%u rad/count=%.7f\n",
        result.lowCount,
        result.centerCount,
        result.highCount,
        result.radiansPerCount);
  } else {
    Serial.println("AUTO CAL: SIMULATION FAILED");
  }

  safeStop();
  Serial.println("AUTO CAL: motors OFF; no calibration saved");
}

void pollCalibrationRequest() {
  enum class RequestState {
    WaitNeutral,
    Ready,
    Holding,
    WaitRelease
  };

  static RequestState state = RequestState::WaitNeutral;
  static uint32_t holdStartedMs = 0;

  const bool allowed =
      ibus.fresh() &&
      ibus.ch[4] <= 1200 &&
      ibus.ch[5] <= 1200 &&
      std::abs(static_cast<int>(ibus.ch[1]) - 1500) <= 60;

  if (!allowed) {
    state = RequestState::WaitNeutral;
    return;
  }

  const bool neutral =
      std::abs(static_cast<int>(ibus.ch[0]) - 1500) <= 60;

  const bool left = ibus.ch[0] <= 1100;

  switch (state) {
    case RequestState::WaitNeutral:
      if (neutral) state = RequestState::Ready;
      break;

    case RequestState::Ready:
      if (left) {
        holdStartedMs = millis();
        state = RequestState::Holding;
      }
      break;

    case RequestState::Holding:
      if (!left) {
        state = RequestState::WaitNeutral;
      } else if (millis() - holdStartedMs >= 3000) {
        state = RequestState::WaitRelease;
        Serial.println("CAL: request armed; return CH1 to center");
      }
      break;

    case RequestState::WaitRelease:
      if (neutral) {
        safeStop();
        Serial.println("CAL: REQUEST DETECTED");
        Serial.println("CAL: diagnostic only; motors remain OFF");
        runAutoCalibrationDryRun();
        startSteeringSimulation();
        state = RequestState::Ready;
      } else if (!left) {
        // Allow normal stick travel back toward center.
      }
      break;
  }
}

bool readAs5600(uint16_t & rawAngle, uint8_t & status, uint8_t & agc) {
  Wire.beginTransmission(kAs5600Addr);
  Wire.write(0x0B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAs5600Addr, static_cast<uint8_t>(1)) != 1) return false;
  status = Wire.read();

  Wire.beginTransmission(kAs5600Addr);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAs5600Addr, static_cast<uint8_t>(2)) != 2) return false;
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  rawAngle = (static_cast<uint16_t>(hi & 0x0F) << 8) | lo;

  Wire.beginTransmission(kAs5600Addr);
  Wire.write(0x1A);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAs5600Addr, static_cast<uint8_t>(1)) != 1) return false;
  agc = Wire.read();
  // Require MD (magnet detected) and reject MH (too strong). ML (too weak) is
  // accepted, matching the vehicle firmware's deliberately wide air gap.
  return (status & 0x28) == 0x20;
}


// Real-sensor calibration with physical motor power disconnected.
// Captures operator-positioned wheels without energizing actuators.

bool calibrationSafetyOk() {
  return ibus.fresh() &&
         digitalReadFast(kPinSense) &&
         ibus.ch[4] <= 1200 &&
         ibus.ch[5] <= 1200 &&
         std::abs(static_cast<int>(ibus.ch[1]) - 1500) <= 60;
}

bool captureStableSteering(uint16_t & result) {
  constexpr unsigned sampleCount = 20;
  constexpr uint16_t maxSpread = 10;

  uint32_t sum = 0;
  uint16_t low = 4095;
  uint16_t high = 0;

  for (unsigned i = 0; i < sampleCount; ++i) {
    safeStop();
    ibus.poll();

    if (!calibrationSafetyOk()) {
      Serial.println("REAL CAL: safety condition lost");
      return false;
    }

    uint16_t raw = 0;
    uint8_t status = 0;
    uint8_t agc = 0;

    if (!readAs5600(raw, status, agc)) {
      Serial.printf(
          "REAL CAL: invalid sensor raw=%u status=0x%02X agc=%u\n",
          raw, status, agc);
      return false;
    }

    sum += raw;
    if (raw < low) low = raw;
    if (raw > high) high = raw;

    delay(10);
  }

  ibus.poll();
  if (!calibrationSafetyOk()) return false;

  if (high - low > maxSpread) {
    Serial.println("REAL CAL: unstable samples");
    return false;
  }

  result = static_cast<uint16_t>(
      (sum + sampleCount / 2) / sampleCount);

  Serial.printf(
      "REAL CAL: captured=%u spread=%u\n",
      result, high - low);

  return true;
}

bool waitCalibrationPosition(const char * position) {
  Serial.printf(
      "REAL CAL: place wheels at %s; press Enter (q to abort)\n",
      position);

  const uint32_t started = millis();

  while (millis() - started < 30000) {
    safeStop();
    ibus.poll();

    if (!calibrationSafetyOk()) {
      Serial.println("REAL CAL: safety condition lost");
      return false;
    }

    uint16_t raw = 0;
    uint8_t status = 0;
    uint8_t agc = 0;

    if (!readAs5600(raw, status, agc)) {
      Serial.printf(
          "REAL CAL: invalid sensor status=0x%02X agc=%u\n",
          status, agc);
      return false;
    }

    if (Serial.available()) {
      const char c = static_cast<char>(Serial.read());

      if (c == 'q' || c == 'Q') return false;
      if (c == '\n') return true;
    }

    delay(5);
  }

  Serial.println("REAL CAL: position timeout");
  return false;
}

void runRealSteeringCalibration(float leftDeg, float rightDeg) {
  safeStop();
  ibus.poll();

  Serial.println("REAL CAL: START (MOTORS OFF)");

  if (!calibrationSafetyOk()) {
    Serial.println("REAL CAL: BLOCKED by safety conditions");
    return;
  }

  uint16_t raw = 0;
  uint8_t status = 0;
  uint8_t agc = 0;

  if (!readAs5600(raw, status, agc)) {
    Serial.printf(
        "REAL CAL: BLOCKED sensor status=0x%02X agc=%u\n",
        status, agc);
    return;
  }

  mitt_cal::SteeringAutoCal sequence;
  sequence.start(leftDeg, rightDeg);

  const char * positions[] = {
      "LEFT", "CENTER", "RIGHT", "CENTER"
  };

  for (unsigned cycle = 0; cycle < 3; ++cycle) {
    Serial.printf("REAL CAL: cycle %u/3\n", cycle + 1);

    for (unsigned pos = 0; pos < 4; ++pos) {
      uint16_t sample = 0;

      if (!waitCalibrationPosition(positions[pos]) ||
          !captureStableSteering(sample)) {
        sequence.abort();
        safeStop();
        Serial.println("REAL CAL: ABORTED; previous calibration preserved");
        return;
      }

      sequence.capture(sample, true);

      if (sequence.state() == mitt_cal::AutoCalState::Failed) {
        safeStop();
        Serial.println("REAL CAL: validation failed");
        return;
      }
    }
  }

  safeStop();
  ibus.poll();

  if (!calibrationSafetyOk() ||
      !readAs5600(raw, status, agc)) {
    Serial.println("REAL CAL: final safety check failed");
    return;
  }

  const auto & result = sequence.result();

  if (!result.ok) {
    Serial.println("REAL CAL: FAILED");
    return;
  }

  cal.steering = result;
  cal.leftDeg = leftDeg;
  cal.rightDeg = rightDeg;

  Serial.printf(
      "REAL CAL: PASS low=%u center=%u high=%u rad/count=%.7f\n",
      result.lowCount,
      result.centerCount,
      result.highCount,
      result.radiansPerCount);

  Serial.println("REAL CAL: result stored in RAM only");
}

bool probeI2c(TwoWire & bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return bus.endTransmission() == 0;
}

size_t readLine(char * buf, size_t cap) {
  size_t len = 0;
  while (true) {
    ibus.poll();
    if (!Serial.available()) {
      delay(5);
      continue;
    }
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      return len;
    }
    if (len + 1 < cap) buf[len++] = c;
  }
}

float promptFloat(const char * label, float fallback) {
  Serial.printf("%s [default %.2f]: ", label, fallback);
  char line[32];
  const size_t n = readLine(line, sizeof(line));
  if (n == 0) {
    Serial.printf("%.2f\n", fallback);
    return fallback;
  }
  char * end = nullptr;
  const float val = std::strtof(line, &end);
  if (end == line || !std::isfinite(val)) {
    Serial.printf("Invalid input, using default %.2f\n", fallback);
    return fallback;
  }
  Serial.printf("%.4f\n", val);
  return val;
}

void waitEnter(const char * prompt) {
  Serial.println(prompt);
  char line[16];
  readLine(line, sizeof(line));
}


// Development-only EEPROM storage.
// Stored records must never authorize motor actuation.

constexpr int kCalEepromAddress = 0;

bool calibrationStorageAvailable() {
  return EEPROM.length() >=
      kCalEepromAddress + sizeof(mitt_cal::CalibrationRecord);
}

bool readStoredCalibration(mitt_cal::CalibrationRecord & record) {
  if (!calibrationStorageAvailable()) return false;

  EEPROM.get(kCalEepromAddress, record);

  return mitt_cal::validateCalibration(
      record, cal.vehicleNumber);
}

void printStoredCalibration() {
  safeStop();

  mitt_cal::CalibrationRecord record{};

  if (!readStoredCalibration(record)) {
    Serial.println("EEPROM: EMPTY OR INVALID");
    return;
  }

  const auto result = mitt_cal::computeSteeringCal(
      record.leftRaw,
      record.centerRaw,
      record.rightRaw,
      record.leftDeg,
      record.rightDeg);

  Serial.println("EEPROM: VALID DEVELOPMENT RECORD");
  Serial.printf("  vehicle=%u version=%u\n",
      record.vehicle, record.version);

  Serial.printf("  low=%u center=%u high=%u\n",
      result.lowCount,
      result.centerCount,
      result.highCount);

  Serial.printf("  leftDeg=%.2f rightDeg=%.2f\n",
      record.leftDeg, record.rightDeg);

  Serial.printf("  rad/count=%.7f\n",
      result.radiansPerCount);

  Serial.printf("  CRC=0x%08lX\n",
      static_cast<unsigned long>(record.crc));

  Serial.println("  actuationApproved=NO");
}

void saveDevelopmentCalibration() {
  safeStop();

  if (cal.vehicleNumber != 3) {
    Serial.println("EEPROM: BLOCKED vehicle mismatch");
    return;
  }

  if (!calibrationStorageAvailable()) {
    Serial.println("EEPROM: insufficient capacity");
    return;
  }

  const auto record = mitt_cal::developmentCalibration();

  if (!mitt_cal::validateCalibration(record, 3)) {
    Serial.println("EEPROM: invalid source record");
    return;
  }

  mitt_cal::CalibrationRecord existing{};
  EEPROM.get(kCalEepromAddress, existing);

  if (std::memcmp(&existing, &record, sizeof(record)) == 0) {
    Serial.println("EEPROM: unchanged; write skipped");
    return;
  }

  // Do not overwrite unknown or corrupted non-empty records.
  const auto * bytes =
      reinterpret_cast<const uint8_t*>(&existing);

  bool empty = true;

  for (size_t i = 0; i < sizeof(existing); ++i) {
    if (bytes[i] != 0xFF) empty = false;
  }

  if (!empty &&
      !mitt_cal::validateCalibration(existing, 3)) {
    Serial.println("EEPROM: BLOCKED unknown existing data");
    return;
  }

  EEPROM.put(kCalEepromAddress, record);

  mitt_cal::CalibrationRecord verify{};
  EEPROM.get(kCalEepromAddress, verify);

  if (!mitt_cal::validateCalibration(verify, 3) ||
      std::memcmp(&verify, &record, sizeof(record)) != 0) {
    Serial.println("EEPROM: WRITE VERIFICATION FAILED");
    return;
  }

  Serial.println("EEPROM: SAVE PASS");
  printStoredCalibration();
}

void loadDevelopmentCalibration() {
  safeStop();

  mitt_cal::CalibrationRecord record{};

  if (!readStoredCalibration(record)) {
    Serial.println("EEPROM: LOAD FAILED");
    return;
  }

  Serial.println("EEPROM: LOAD PASS");
  printStoredCalibration();

  // Intentionally do not modify cal.steering.
  Serial.println("EEPROM: development data only");
}


// Non-blocking closed-loop steering simulation.
// No simulated PWM is sent to physical actuators.

mitt_cal::AutoSteering simController;
uint16_t simRaw = 0;
uint32_t simLastTick = 0;
uint32_t simLastPrint = 0;

bool simulationRcOk() {
  return ibus.fresh() &&
         ibus.ch[4] <= 1200 &&
         ibus.ch[5] <= 1200 &&
         std::abs(static_cast<int>(ibus.ch[0]) - 1500) <= 60 &&
         std::abs(static_cast<int>(ibus.ch[1]) - 1500) <= 60;
}

void startSteeringSimulation() {
  safeStop();
  ibus.poll();

  if (simController.active()) return;

  if (!simulationRcOk() ||
      !digitalReadFast(kPinSense)) {
    Serial.println("SIM: BLOCKED safety conditions");
    return;
  }

  mitt_cal::CalibrationRecord record{};

  if (!readStoredCalibration(record)) {
    Serial.println("SIM: BLOCKED invalid EEPROM record");
    return;
  }

  const uint32_t now = millis();

  if (!simController.start(record, now)) {
    Serial.println("SIM: START FAILED");
    return;
  }

  simRaw = record.centerRaw;
  simLastTick = now;
  simLastPrint = now;

  Serial.println("SIM: CLOSED LOOP START");
  Serial.println("SIM: virtual motor only; relay OFF");
  Serial.println("SIM: change RC switch or press q to abort");
}

void pollSteeringSimulation() {
  if (!simController.active()) return;

  safeStop();

  const uint32_t now = millis();

  if (!simulationRcOk() ||
      !digitalReadFast(kPinSense)) {
    simController.abort();
    Serial.println("SIM: ABORTED safety condition lost");
    return;
  }

  if (now - simLastTick > 100) {
    simController.abort();
    Serial.println("SIM: ABORTED control timing");
    return;
  }

  if (now - simLastTick < 10) return;

  simLastTick = now;

  mitt_cal::SweepInput in{};

  in.nowMs = now;
  in.raw = simRaw;

  // Synthetic sensor and virtual enable only.
  // Physical CH6 remains KILL throughout simulation.
  in.sensorValid = true;
  in.autoEnabled = true;

  in.rcFresh = ibus.fresh();
  in.senseLive = digitalReadFast(kPinSense);
  in.master = ibus.ch[4] <= 1200;

  in.throttleNeutral =
      std::abs(static_cast<int>(ibus.ch[1]) - 1500) <= 60;

  const auto out = simController.update(in);

  const int effort = out.simulatedPulseUs - 1500;

  int movement = effort / 8;

  if (movement == 0 && effort != 0) {
    movement = effort > 0 ? 1 : -1;
  }

  simRaw = static_cast<uint16_t>(
      static_cast<int>(simRaw) + movement);

  if (now - simLastPrint >= 250) {
    simLastPrint = now;

    Serial.printf(
        "SIM: cycle=%u/3 state=%d raw=%u target=%u virtualPWM=%d\n",
        simController.cycle(),
        static_cast<int>(out.state),
        simRaw,
        out.targetRaw,
        out.simulatedPulseUs);
  }

  if (out.state == mitt_cal::SweepState::Done) {
    safeStop();
    Serial.printf("SIM: COMPLETE cycles=%u finalRaw=%u\n",
        simController.cycle(), simRaw);
    Serial.println("SIM: motors OFF; EEPROM unchanged");
  }

  if (out.state == mitt_cal::SweepState::Fault) {
    safeStop();
    Serial.printf("SIM: FAULT %s\n",
        out.fault ? out.fault : "unknown");
  }
}

void printMenu() {
  Serial.println(F("============================================================"));
  Serial.printf("MRider Calibration Wizard (vehicle %d)  [Relay=OFF, PWM=1500]\n", cal.vehicleNumber);
  Serial.println(F("  1 : Sensor health check (AS5600, BNO085, SENSE, Enc, i-BUS)"));
  Serial.println(F("  2 : Steering AS5600 calibration (center / left / right)"));
  Serial.println(F("  3 : Drive encoder rollout (encoderReverse + metersPerTick)"));
  Serial.println(F("  4 : RC i-BUS & TX-OFF failsafe verification"));
  Serial.println(F("  5 : Actuator polarity & effort probe (WHEELS OFF ONLY)"));
  Serial.println(F("  p : Print ready-to-paste VehicleConfig for vehicle_config.hpp"));
  Serial.println(F("  v : Set vehicle number (1, 2, 3, or 88)"));
  Serial.println(F("  6 : Repeated real steering calibration (MOTORS OFF)"));
  Serial.println(F("  7 : Save development calibration to EEPROM"));
  Serial.println(F("  8 : Load development calibration from EEPROM"));
  Serial.println(F("  9 : Inspect EEPROM calibration"));
  Serial.println(F("  s : Closed-loop steering simulation"));
  Serial.println(F("  h : Show this menu"));
  Serial.println(F("============================================================"));
}

void step1HealthCheck() {
  safeStop();
  Serial.println(F("\n--- [Step 1] Sensor Health Check ---"));

  uint16_t raw = 0;
  uint8_t status = 0, agc = 0;
  const bool asPresent = probeI2c(Wire, kAs5600Addr);
  if (!asPresent) {
    Serial.println(F("AS5600 (Wire 18/19):  FAIL (no ACK at 0x36)"));
  } else {
    const bool magOk = readAs5600(raw, status, agc);
    Serial.printf("AS5600 (Wire 18/19):  %s raw=%u status=0x%02X agc=%u\n",
                  magOk ? "PASS" : "WARN(magnet)", raw, status, agc);
  }

  const bool bno4a = probeI2c(Wire1, 0x4A);
  const bool bno4b = probeI2c(Wire1, 0x4B);
  if (bno4a || bno4b) {
    Serial.printf("BNO085 (Wire1 17/16): PASS (addr=0x%02X)\n", bno4a ? 0x4A : 0x4B);
  } else {
    Serial.println(F("BNO085 (Wire1 17/16): INFO (not detected at 0x4A/0x4B)"));
  }

  const bool sense = digitalReadFast(kPinSense);
  Serial.printf("E-stop SENSE (pin20): %s\n", sense ? "HIGH (authority power live)" : "LOW (E-stop pressed or coil power off)");
  Serial.printf("Drive Enc (pins 0/1): raw_ticks=%ld\n", static_cast<long>(enc.read()));

  const uint32_t t0 = millis();
  while (millis() - t0 < 200) ibus.poll();
  if (ibus.fresh()) {
    Serial.printf("i-BUS (Serial3 p15):  PASS CH1=%u CH2=%u CH5=%u CH6=%u\n",
                  ibus.ch[0], ibus.ch[1], ibus.ch[4], ibus.ch[5]);
  } else {
    Serial.println(F("i-BUS (Serial3 p15):  TIMEOUT (no valid frames in 200 ms)"));
  }
  Serial.println();
}

void step2SteeringCal() {
  safeStop();
  Serial.println(F("\n--- [Step 2] Steering AS5600 Calibration (Motors OFF) ---"));
  const float leftDeg = promptFloat("Measured max LEFT road-wheel angle (deg)", 20.0f);
  const float rightDeg = promptFloat("Measured max RIGHT road-wheel angle (deg)", 20.0f);

  uint16_t centerRaw = 0, leftRaw = 0, rightRaw = 0;
  uint8_t status = 0, agc = 0;

  waitEnter("Place front wheels STRAIGHT (center) and press Enter...");
  if (!readAs5600(centerRaw, status, agc)) {
    Serial.printf("FAIL: AS5600 magnet/read invalid (status=0x%02X)\n", status);
    return;
  }
  Serial.printf("  captured centerCount = %u (agc=%u)\n", centerRaw, agc);

  waitEnter("Turn front wheels to FULL LEFT lock and press Enter...");
  if (!readAs5600(leftRaw, status, agc)) {
    Serial.printf("FAIL: AS5600 magnet/read invalid (status=0x%02X)\n", status);
    return;
  }
  Serial.printf("  captured leftRaw     = %u (agc=%u)\n", leftRaw, agc);

  waitEnter("Turn front wheels to FULL RIGHT lock and press Enter...");
  if (!readAs5600(rightRaw, status, agc)) {
    Serial.printf("FAIL: AS5600 magnet/read invalid (status=0x%02X)\n", status);
    return;
  }
  Serial.printf("  captured rightRaw    = %u (agc=%u)\n", rightRaw, agc);

  cal.steering = mitt_cal::computeSteeringCal(leftRaw, centerRaw, rightRaw, leftDeg, rightDeg);
  if (!cal.steering.ok) {
    Serial.printf("FAIL: %s\n\n", cal.steering.error);
    return;
  }
  cal.leftDeg = leftDeg;
  cal.rightDeg = rightDeg;
  Serial.printf("PASS: lowCount=%u centerCount=%u highCount=%u radiansPerCount=%.6f\n\n",
                cal.steering.lowCount, cal.steering.centerCount,
                cal.steering.highCount, cal.steering.radiansPerCount);
}

void step3DriveRollout() {
  safeStop();
  Serial.println(F("\n--- [Step 3] Drive Encoder Rollout (Motors OFF) ---"));
  const float distM = promptFloat("Rollout straight-line distance (m)", 5.0f);

  waitEnter("Mark starting line on the floor and press Enter to zero ticks...");
  const int32_t startTicks = enc.read();
  Serial.printf("  start raw ticks = %ld\n", static_cast<long>(startTicks));

  waitEnter("Roll the vehicle STRAIGHT FORWARD by the exact distance, then press Enter...");
  const int32_t endTicks = enc.read();
  const int32_t delta = endTicks - startTicks;
  Serial.printf("  end raw ticks = %ld (delta = %ld)\n",
                static_cast<long>(endTicks), static_cast<long>(delta));

  cal.rollout = mitt_cal::computeRolloutCal(delta, distM);
  if (!cal.rollout.ok) {
    Serial.printf("FAIL: %s\n\n", cal.rollout.error);
    return;
  }
  Serial.printf("PASS: encoderReverse=%s metersPerTick=%.6f (%.2f ticks/m)\n\n",
                cal.rollout.encoderReverse ? "true" : "false",
                cal.rollout.metersPerTick,
                1.0f / cal.rollout.metersPerTick);
}

void step4FailsafeCheck() {
  safeStop();
  Serial.println(F("\n--- [Step 4] RC i-BUS & TX-OFF Failsafe Check ---"));
  waitEnter("Turn RC transmitter ON (CH5=Teensy, CH6=KILL, sticks centered), then press Enter...");

  const uint32_t t0 = millis();
  while (millis() - t0 < 300) ibus.poll();
  if (!ibus.fresh()) {
    Serial.println(F("FAIL: No i-BUS signal with transmitter ON. Check Serial3 pin 15 and binding.\n"));
    return;
  }
  Serial.printf("  TX ON:  CH1=%u CH2=%u CH5=%u CH6=%u\n",
                ibus.ch[0], ibus.ch[1], ibus.ch[4], ibus.ch[5]);

  waitEnter("Now turn RC transmitter OFF, wait 2 seconds, then press Enter...");
  const uint32_t t1 = millis();
  while (millis() - t1 < 500) ibus.poll();

  const bool timedOut = !ibus.fresh();
  const auto res = mitt_cal::evaluateReceiverFailsafe(
      timedOut, ibus.ch[0], ibus.ch[1], ibus.ch[5]);
  if (timedOut) {
    Serial.println(F("  TX OFF: i-BUS frames stopped (timeout > 100 ms)"));
  } else {
    Serial.printf("  TX OFF: CH1=%u CH2=%u CH5=%u CH6=%u\n",
                  ibus.ch[0], ibus.ch[1], ibus.ch[4], ibus.ch[5]);
  }
  Serial.println(res.reason);
  cal.failsafeVerified = res.ok;
  Serial.println();
}

void step5ActuatorProbe() {
  safeStop();
  Serial.println(F("\n--- [Step 5] Actuator Polarity & Effort Probe (WHEELS OFF ONLY) ---"));
  if (!cal.steering.ok || !cal.rollout.ok) {
    Serial.println(F("Complete Steps 2 and 3 first so angle and wheel scale are known.\n"));
    return;
  }
  if (!digitalReadFast(kPinSense)) {
    Serial.println(F("BLOCKED: E-stop SENSE (pin 20) is LOW. Release E-stop with wheels off the ground.\n"));
    return;
  }

  Serial.print(F("CONFIRM wheels are OFF the ground and CH5=Teensy. Type ARM to run gentle pulse: "));
  char line[16];
  readLine(line, sizeof(line));
  if (std::strcmp(line, "ARM") != 0) {
    Serial.println(F("Cancelled.\n"));
    return;
  }

  // Energize relay at neutral and hold briefly so MDDS30 sees 1500 us.
  steerServo.writeMicroseconds(kNeutralUs);
  driveServo.writeMicroseconds(kNeutralUs);
  digitalWriteFast(kPinRelay, HIGH);
  delay(250);

  // 5a: Steering polarity probe (+120 us for 350 ms).
  uint16_t raw0 = 0, raw1 = 0;
  uint8_t st = 0, agc = 0;
  const bool ok0 = readAs5600(raw0, st, agc);
  steerServo.writeMicroseconds(kNeutralUs + kProbeDeltaUs);
  delay(350);
  steerServo.writeMicroseconds(kNeutralUs);
  delay(100);
  const bool ok1 = readAs5600(raw1, st, agc);

  if (ok0 && ok1) {
    const int32_t dRaw = static_cast<int32_t>(raw1) - static_cast<int32_t>(raw0);
    cal.steeringPolarity = mitt_cal::computeSteeringPolarity(dRaw, cal.steering.radiansPerCount);
    Serial.printf("  Steering probe (+%d us): raw %u -> %u (delta=%ld) => polarity=%d\n",
                  kProbeDeltaUs, raw0, raw1, static_cast<long>(dRaw), cal.steeringPolarity);
  } else {
    Serial.println(F("  Steering probe: AS5600 read failed"));
  }

  // 5b: Drive polarity & open-loop effort probe (+120 us for 600 ms).
  const int32_t tStart = enc.read();
  const uint32_t usStart = micros();
  driveServo.writeMicroseconds(kNeutralUs + kProbeDeltaUs);
  delay(600);
  const int32_t tEnd = enc.read();
  const uint32_t usElapsed = micros() - usStart;
  safeStop();

  const int32_t rawDelta = tEnd - tStart;
  const int32_t fwdSignedDelta = cal.rollout.encoderReverse ? -rawDelta : rawDelta;
  cal.drivePolarity = mitt_cal::computeDrivePolarity(fwdSignedDelta);
  const float speedMps =
      static_cast<float>(fwdSignedDelta) * cal.rollout.metersPerTick * (1e6f / usElapsed);
  cal.effortUsPerMps = mitt_cal::computeEffortUsPerMps(kProbeDeltaUs, speedMps);
  Serial.printf("  Drive probe    (+%d us): fwdTicks=%ld speed=%.3f m/s => polarity=%d effortUsPerMps=%.1f\n\n",
                kProbeDeltaUs, static_cast<long>(fwdSignedDelta), speedMps,
                cal.drivePolarity, cal.effortUsPerMps);
}

void printVehicleConfigSnippet() {
  Serial.println(F("\n// ===== Paste into firmware/vehicle/src/vehicle_config.hpp ====="));
  Serial.printf("constexpr VehicleConfig vehicle%d = []() {\n", cal.vehicleNumber);
  Serial.println(F("    VehicleConfig cfg{};"));

  if (cal.steering.ok) {
    Serial.printf("    cfg.steering.lowCount = %u;\n", cal.steering.lowCount);
    Serial.printf("    cfg.steering.centerCount = %u;\n", cal.steering.centerCount);
    Serial.printf("    cfg.steering.highCount = %u;\n", cal.steering.highCount);
    Serial.printf("    cfg.steering.radiansPerCount = %.6ff;\n", cal.steering.radiansPerCount);
  } else {
    Serial.println(F("    // TODO: run Step 2 (Steering AS5600 calibration)"));
  }

  Serial.println(F("    // Starter PID gains — tune on Stage 1 bench (P first, then D, then small I):"));
  Serial.println(F("    cfg.steering.kp = 350.0f;"));
  Serial.println(F("    cfg.steering.ki = 0.0f;"));
  Serial.println(F("    cfg.steering.kd = 15.0f;"));
  Serial.println(F("    cfg.steering.maxEffortUs = 180;"));
  Serial.printf("    cfg.steering.polarity = %d; // %s\n",
                cal.steeringPolarity,
                cal.steeringPolarity ? "measured in Step 5" : "TODO: run Step 5 (+1 or -1)");

  if (cal.rollout.ok) {
    Serial.printf("    cfg.drive.metersPerTick = %.6ff;\n", cal.rollout.metersPerTick);
    Serial.printf("    cfg.drive.encoderReverse = %s;\n",
                  cal.rollout.encoderReverse ? "true" : "false");
  } else {
    Serial.println(F("    // TODO: run Step 3 (Drive encoder rollout)"));
  }

  Serial.println(F("    cfg.drive.speedLimitMps = 0.60f; // walking-pace starter cap (<= 1.0)"));
  Serial.printf("    cfg.drive.effortUsPerMps = %.1ff; // %s\n",
                cal.effortUsPerMps > 0.0f ? cal.effortUsPerMps : 200.0f,
                cal.effortUsPerMps > 0.0f ? "initial estimate from Step 5 (verify on ground)"
                                          : "starter value (run Step 5 or kbd_drive)");
  Serial.println(F("    cfg.drive.slewUsPerSecond = 400.0f;"));
  Serial.println(F("    cfg.drive.maxEffortUs = 180;"));
  Serial.printf("    cfg.drive.polarity = %d; // %s\n",
                cal.drivePolarity,
                cal.drivePolarity ? "measured in Step 5" : "TODO: run Step 5 (+1 or -1)");

  Serial.printf("    cfg.receiverFailsafeVerified = %s; // %s\n",
                cal.failsafeVerified ? "true" : "false",
                cal.failsafeVerified ? "verified in Step 4" : "TODO: pass Step 4");
  Serial.println(F("    return cfg;"));
  Serial.println(F("}();"));
  Serial.println(F("// =============================================================="));
  const float eff = cal.effortUsPerMps > 0.0f ? cal.effortUsPerMps : 200.0f;
  Serial.printf(
      "MITT_CAL_JSON {\"vehicle\":%d,\"leftDeg\":%.2f,\"rightDeg\":%.2f,"
      "\"steering\":{\"lowCount\":%u,\"centerCount\":%u,\"highCount\":%u,"
      "\"radiansPerCount\":%.7f,\"kp\":350.0,\"ki\":0.0,\"kd\":15.0,"
      "\"maxEffortUs\":180,\"polarity\":%d},"
      "\"drive\":{\"metersPerTick\":%.7f,\"speedLimitMps\":0.60,"
      "\"effortUsPerMps\":%.2f,\"slewUsPerSecond\":400.0,\"maxEffortUs\":180,"
      "\"polarity\":%d,\"encoderReverse\":%s},"
      "\"receiverFailsafeVerified\":%s}\n\n",
      cal.vehicleNumber, cal.leftDeg, cal.rightDeg,
      cal.steering.lowCount, cal.steering.centerCount, cal.steering.highCount,
      cal.steering.radiansPerCount, cal.steeringPolarity,
      cal.rollout.metersPerTick, eff, cal.drivePolarity,
      cal.rollout.encoderReverse ? "true" : "false",
      cal.failsafeVerified ? "true" : "false");
}

void setVehicleNumber() {
  Serial.print(F("Enter vehicle number (1, 2, 3, or 88): "));
  char line[16];
  readLine(line, sizeof(line));
  const int v = std::atoi(line);
  if (v == 1 || v == 2 || v == 3 || v == 88) {
    cal.vehicleNumber = v;
    Serial.printf("Selected vehicle %d (ROS domain %d)\n\n", v, 10 + v);
  } else {
    Serial.println(F("Invalid vehicle number.\n"));
  }
}

}  // namespace

void setup() {
  digitalWriteFast(kPinRelay, LOW);
  pinMode(kPinRelay, OUTPUT);
  pinMode(kPinSense, INPUT_PULLDOWN);

  steerServo.attach(kPinPwmSteer);
  driveServo.attach(kPinPwmDrive);
  safeStop();

  Wire.begin();
  Wire.setClock(kI2cHz);
  Wire1.begin();
  Wire1.setClock(kI2cHz);
  Serial3.begin(kIbusBaud);

  enc.setInitConfig();
  enc.init();

  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 4000) {
  }
  printStoredCalibration();
  printMenu();
}

void loop() {
  ibus.poll();

  if (simController.active()) {
    if (Serial.available()) {
      const char c = static_cast<char>(Serial.read());

      if (c == 'q' || c == 'Q') {
        simController.abort();
        safeStop();
        Serial.println("SIM: operator abort");
        return;
      }
    }

    pollSteeringSimulation();
    return;
  }

  pollCalibrationRequest();
  if (!Serial.available()) return;
  char line[16];
  const size_t n = readLine(line, sizeof(line));
  if (n == 0) return;

  switch (line[0]) {
    case '1': step1HealthCheck(); break;
    case '2': step2SteeringCal(); break;
    case '3': step3DriveRollout(); break;
    case '4': step4FailsafeCheck(); break;
    case '5':
      safeStop();
      Serial.println("BLOCKED: actuator probe pending safety validation");
      break;
    case '6': {
      safeStop();
      const float left = promptFloat(
          "Measured LEFT road-wheel angle (deg)", 0.0f);
      const float right = promptFloat(
          "Measured RIGHT road-wheel angle (deg)", 0.0f);

      if (left <= 0.0f || left > 45.0f ||
          right <= 0.0f || right > 45.0f) {
        Serial.println("REAL CAL: invalid measured angles");
        break;
      }

      runRealSteeringCalibration(left, right);
      break;
    }
    case '7': saveDevelopmentCalibration(); break;
    case '8': loadDevelopmentCalibration(); break;
    case '9': printStoredCalibration(); break;
    case 's': case 'S': startSteeringSimulation(); break;
    case 'p': case 'P': printVehicleConfigSnippet(); break;
    case 'v': case 'V': setVehicleNumber(); break;
    case 'h': case 'H': default: printMenu(); break;
  }
}
