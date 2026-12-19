#include "board.hpp"
#include "vehicle_config.hpp"

#include <Arduino.h>
#include <QuadEncoder.h>
#include <Wire.h>

#include <algorithm>

namespace mitt {
namespace {
constexpr int steerPin = 2, drivePin = 3, sensePin = 20, relayPin = 21;
constexpr unsigned pwmHz = 50;
constexpr uint32_t i2cBudgetUs = 750, rcTimeoutUs = 100000;
constexpr uint16_t rcCenter = 1500;
constexpr uint16_t rcMin = 900, rcMax = 2100;
QuadEncoder encoderInput(1, 0, 1, 0);
uint32_t pwmClock;

class Ibus {
public:
    RcInput sample(uint32_t now) {
        for (unsigned n = 0; n < 96 && Serial3.available(); ++n) {
            accept(static_cast<uint8_t>(Serial3.read()), now);
        }
        if (now - updatedUs >= rcTimeoutUs) received = false;
        rc.fresh = received;
        return rc;
    }

private:
    void accept(uint8_t byte, uint32_t now) {
        if (used && now - byteUs > 2 * controlPeriodUs) used = 0;
        byteUs = now;
        if (used == 0 && byte != 0x20) return;
        if (used == 1 && byte != 0x40) {
            used = byte == 0x20 ? 1 : 0;
            return;
        }
        frame[used++] = byte;
        if (used != sizeof(frame)) return;
        used = 0;

        uint16_t checksum = 0xffff;
        for (unsigned i = 0; i < 30; ++i) checksum -= frame[i];
        if (checksum != read16(30)) return;
        const uint16_t steer = readChannel(2), drive = readChannel(4);
        const uint16_t mux = readChannel(10), mode = readChannel(12);
        if (!plausible(steer) || !plausible(drive) || !plausible(mux) || !plausible(mode)) {
            received = false;
            return;
        }

        rc.steering = std::clamp((int(steer) - rcCenter) / 500.0f, -1.0f, 1.0f);
        rc.throttle = std::clamp((int(drive) - rcCenter) / 500.0f, -1.0f, 1.0f);
        rc.mux = mux < 1600 ? Mux::master : mux > 1800 ? Mux::slave : Mux::unknown;
        rc.mode = RcMode::unknown;
        if (mode <= 1200) rc.mode = RcMode::kill;
        if (mode >= 1400 && mode <= 1600) rc.mode = RcMode::manual;
        if (mode >= 1800) rc.mode = RcMode::autonomous;
        updatedUs = now;
        received = true;
    }

    uint16_t read16(unsigned offset) const {
        return uint16_t(frame[offset]) | (uint16_t(frame[offset + 1]) << 8);
    }

    // Channel values are 12 bits. 18-channel i-BUS receivers pack channels 15-18
    // into the top nibble of each word, so a raw read is far out of range.
    uint16_t readChannel(unsigned offset) const { return read16(offset) & 0x0fff; }

    static bool plausible(uint16_t value) { return value >= rcMin && value <= rcMax; }

    uint8_t frame[32]{};
    unsigned used = 0;
    RcInput rc;
    uint32_t updatedUs = 0, byteUs = 0;
    bool received = false;
};

Ibus receiver;

bool readSteeringRegister(uint8_t reg, uint8_t *data, unsigned count) {
    // Wire configures LPI2C1 during setup. Its synchronous API can wait tens
    // of milliseconds, so the timer owns this single bounded transaction.
    auto &bus = IMXRT_LPI2C1;
    constexpr uint32_t errors = LPI2C_MSR_NDF | LPI2C_MSR_ALF |
                                LPI2C_MSR_FEF | LPI2C_MSR_PLTF;
    constexpr uint32_t clear = errors | LPI2C_MSR_SDF | LPI2C_MSR_EPF;
    constexpr uint32_t address = 0x36 << 1;
    const uint32_t transfer[] = {
        LPI2C_MTDR_CMD_START | address, LPI2C_MTDR_CMD_TRANSMIT | reg,
        LPI2C_MTDR_CMD_START | address | 1, LPI2C_MTDR_CMD_RECEIVE | (count - 1),
        LPI2C_MTDR_CMD_STOP
    };

    bus.MSR = clear;
    unsigned sent = 0, received = 0;
    const uint32_t start = ARM_DWT_CYCCNT;
    const uint32_t budget = (F_CPU_ACTUAL / 1000000) * i2cBudgetUs;
    while (uint32_t(ARM_DWT_CYCCNT - start) < budget) {
        const uint32_t status = bus.MSR;
        if (status & errors) break;
        if (sent < 5 && (status & LPI2C_MSR_TDF)) bus.MTDR = transfer[sent++];
        // RDF follows Wire's watermark and can hide the last byte.
        if (received < count && (bus.MFSR & LPI2C_MFSR_RXCOUNT(7))) {
            data[received++] = static_cast<uint8_t>(bus.MRDR);
        }
        if (sent == 5 && received == count && (status & LPI2C_MSR_SDF)) return true;
    }

    const uint32_t failed = bus.MSR;
    bus.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    bus.MSR = clear;
    if ((failed & LPI2C_MSR_MBF) && !(failed & (LPI2C_MSR_ALF | LPI2C_MSR_FEF))) {
        bus.MTDR = LPI2C_MTDR_CMD_STOP;
    }
    return false;
}

bool readAngle(uint16_t &angle) {
    uint8_t status = 0, raw[2]{};
    // STATUS and RAW ANGLE have separate address-pointer behavior.
    // Require MD (magnet detected) and reject MH (too strong). ML (too weak) is
    // accepted: vehicle 3 runs with a deliberately wide air gap.
    if (!readSteeringRegister(0x0b, &status, 1) || (status & 0x28) != 0x20 ||
        !readSteeringRegister(0x0c, raw, 2)) return false;
    angle = (uint16_t(raw[0] & 0x0f) << 8) | raw[1];
    return true;
}

uint16_t pwmTicks(int us) {
    return static_cast<uint16_t>((uint64_t(pwmClock) * us + 500000) / 1000000);
}
} // namespace

void startBoard() {
    digitalWriteFast(relayPin, LOW);
    pinMode(relayPin, OUTPUT);
    pinMode(sensePin, INPUT_PULLDOWN);
    Serial3.begin(115200);
    encoderInput.setInitConfig();
    encoderInput.EncConfig.enableReverseDirection = vehicleConfig.drive.encoderReverse;
    encoderInput.init();
    Wire.begin();

    CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
    WDOG1_WMCR = 0;
    constexpr uint16_t setup = WDOG_WCR_SRS | WDOG_WCR_WT(1);
    WDOG1_WCR = setup; // load the one-second period before enabling
    WDOG1_WCR = setup | WDOG_WCR_WDA | WDOG_WCR_WDT | WDOG_WCR_SRE | WDOG_WCR_WDE;

    // Pins 2/3 share FlexPWM4 submodule 2. Load both widths at one frame boundary.
    analogWriteFrequency(steerPin, pwmHz);
    const unsigned prescale = (IMXRT_FLEXPWM4.SM[2].CTRL >> 4) & 0x7;
    pwmClock = F_BUS_ACTUAL >> prescale;
    analogWriteResolution(16);
    constexpr int initialDuty = (neutralUs * pwmHz * 65536LL + 500000) / 1000000;
    analogWrite(steerPin, initialDuty);
    analogWrite(drivePin, initialDuty);
    applyOutputs(Actuation{});
}

BoardSample readBoard(uint32_t nowUs) {
    BoardSample sample;
    sample.rc = receiver.sample(nowUs);
    sample.senseLive = digitalReadFast(sensePin);
    sample.angleValid = readAngle(sample.rawAngle);
    sample.driveTicks = encoderInput.read();
    return sample;
}

void applyOutputs(const Actuation &out) {
    if (!out.relayEnabled) digitalWriteFast(relayPin, LOW);
    auto &pwm = IMXRT_FLEXPWM4;
    constexpr uint16_t submodule = 1 << 2;
    pwm.MCTRL |= FLEXPWM_MCTRL_CLDOK(submodule);
    pwm.SM[2].VAL3 = pwmTicks(out.steeringPulseUs);
    pwm.SM[2].VAL5 = pwmTicks(out.drivePulseUs);
    pwm.MCTRL |= FLEXPWM_MCTRL_LDOK(submodule);
    if (out.relayEnabled) digitalWriteFast(relayPin, HIGH);
}

void feedWatchdog() {
    WDOG1_WSR = 0x5555;
    WDOG1_WSR = 0xAAAA;
}

} // namespace mitt
