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
// Bench verification for the FlySky i-BUS receiver on Serial3 RX (pin 15).
// Prints raw CH1..CH6 pulse widths (us), decoded MUX/mode labels matching
// firmware/vehicle/src/board.cpp, and frame timeout status so transmitter-off
// failsafe behavior can be verified before setting receiverFailsafeVerified.

#include <Arduino.h>

namespace {

constexpr uint32_t kIbusBaud = 115200;
constexpr uint32_t kFrameGapUs = 10000;
constexpr uint32_t kRcTimeoutUs = 100000;
constexpr uint32_t kPrintPeriodMs = 200;
constexpr uint16_t kRcMinUs = 900;
constexpr uint16_t kRcMaxUs = 2100;

uint8_t frame[32]{};
unsigned used = 0;
uint32_t lastByteUs = 0;
uint32_t lastValidUs = 0;
uint32_t validFrames = 0;
uint32_t badChecksums = 0;
uint16_t channels[6]{};
bool haveFrame = false;

uint16_t read16(unsigned offset) {
  return static_cast<uint16_t>(frame[offset]) |
         (static_cast<uint16_t>(frame[offset + 1]) << 8);
}

const char * decodeMux(uint16_t ch5) {
  if (ch5 < kRcMinUs || ch5 > kRcMaxUs) return "INVALID";
  if (ch5 < 1600) return "MASTER(Teensy)";
  if (ch5 > 1800) return "SLAVE(RC-direct)";
  return "UNKNOWN";
}

const char * decodeMode(uint16_t ch6) {
  if (ch6 < kRcMinUs || ch6 > kRcMaxUs) return "INVALID";
  if (ch6 <= 1200) return "KILL";
  if (ch6 >= 1400 && ch6 <= 1600) return "MANUAL";
  if (ch6 >= 1800) return "AUTO";
  return "UNKNOWN";
}

void acceptByte(uint8_t byte, uint32_t nowUs) {
  if (used && nowUs - lastByteUs > kFrameGapUs) used = 0;
  lastByteUs = nowUs;

  if (used == 0 && byte != 0x20) return;
  if (used == 1 && byte != 0x40) {
    used = (byte == 0x20) ? 1 : 0;
    return;
  }

  frame[used++] = byte;
  if (used != sizeof(frame)) return;
  used = 0;

  uint16_t checksum = 0xFFFF;
  for (unsigned i = 0; i < 30; ++i) checksum -= frame[i];
  if (checksum != read16(30)) {
    ++badChecksums;
    return;
  }

  uint16_t candidate[6]{};
  bool plausible = true;

  for (unsigned ch = 0; ch < 6; ++ch) {
    // Channel values are 12 bits. 18-channel i-BUS receivers pack channels
    // 15-18 into the top nibble of each word.
    candidate[ch] = read16(2 + ch * 2) & 0x0FFF;

    if (candidate[ch] < kRcMinUs ||
        candidate[ch] > kRcMaxUs) {
      plausible = false;
    }
  }

  if (!plausible) {
    haveFrame = false;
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

    return;
  }

  for (unsigned ch = 0; ch < 6; ++ch) {
    channels[ch] = candidate[ch];
  }

  lastValidUs = nowUs;
  haveFrame = true;
  ++validFrames;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 4000) {
  }

  Serial3.begin(kIbusBaud);

  Serial.println();
  Serial.println(F("MRider bench -- i-BUS receiver & failsafe check"));
  Serial.println(F("Serial3 RX = pin 15 @ 115200 8N1 (verify idle voltage <= 3.3 V first)"));
  Serial.println(F("Turn transmitter OFF to verify CH6 -> KILL (<=1200) and sticks -> 1500."));
  Serial.println();
}

void loop() {
  while (Serial3.available()) {
    acceptByte(static_cast<uint8_t>(Serial3.read()), micros());
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastPrintMs < kPrintPeriodMs) return;
  lastPrintMs = nowMs;

  const uint32_t nowUs = micros();
  const bool fresh = haveFrame && (nowUs - lastValidUs < kRcTimeoutUs);
  if (!fresh) {
    Serial.printf("TIMEOUT  no valid i-BUS frame in >100 ms (valid=%lu bad_csum=%lu)\n",
                  static_cast<unsigned long>(validFrames),
                  static_cast<unsigned long>(badChecksums));
    return;
  }

  Serial.printf(
      "CH1=%4u CH2=%4u CH3=%4u CH4=%4u CH5=%4u[%s] CH6=%4u[%s] (ok=%lu err=%lu)\n",
      channels[0], channels[1], channels[2], channels[3],
      channels[4], decodeMux(channels[4]),
      channels[5], decodeMode(channels[5]),
      static_cast<unsigned long>(validFrames),
      static_cast<unsigned long>(badChecksums));
}
