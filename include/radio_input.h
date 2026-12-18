#pragma once

#include <stdint.h>
#include "sbus_protocol.h"

namespace RadioFailsafe {
// MC8RE-V2 factory failsafe sends 900 us on PWM CH3.
// The narrow window avoids confusing it with a normally trimmed 880 us endpoint.
constexpr uint16_t CH3_FAILSAFE_MIN_US = 890;
constexpr uint16_t CH3_FAILSAFE_MAX_US = 910;
// Accept ordinary CH3 commands only inside its configured working pulse band.
// Other PWM channels keep the wider 800..2200 us plausibility check.
constexpr uint16_t CH3_VALID_MIN_US = 950;
constexpr uint16_t CH3_VALID_MAX_US = 2050;
inline bool isCh3FailsafePulse(uint16_t pulseUs) {
    return pulseUs >= CH3_FAILSAFE_MIN_US && pulseUs <= CH3_FAILSAFE_MAX_US;
}
inline bool isCh3OperatingPulse(uint16_t pulseUs) {
    return pulseUs >= CH3_VALID_MIN_US && pulseUs <= CH3_VALID_MAX_US;
}
} // namespace RadioFailsafe

struct RadioChannelReading {
    uint16_t pulseUs = 0;
    uint32_t ageMs = 0;
    bool valid = false;
};

struct RadioSnapshot {
    RadioChannelReading ch1;
    RadioChannelReading ch2;
    RadioChannelReading ch3;
    RadioChannelReading ch4;
    RadioChannelReading ch7;
    RadioChannelReading ch8;
    // True only while fresh SBUS frames explicitly carry the failsafe flag.
    bool sbusFailsafe = false;
    // Indicates that the SBUS stream delivered a recent, correctly decoded frame.
    bool sbusFrameFresh = false;
    // True while the latest fresh SBUS frame reports one or more lost frames.
    bool sbusFrameLost = false;
    // True after three consecutive fresh SBUS frames report frame loss.
    bool sbusPersistentFrameLoss = false;
    // CH3 PWM equals the receiver fixed failsafe value (900 us).
    bool ch3ReceiverFailsafe = false;
    // Fresh CH3 PWM outside its permitted normal command band.
    bool ch3PulseOutOfRange = false;
    // MIN/CENTER/MAX калибруются только для CH1–CH4.
    // CH7 считывается как PWM, CH8 декодируется из SBUS; они не калибруются.
    bool calibrationInputsValid() const {
        return ch1.valid && ch2.valid && ch3.valid && ch4.valid;
    }

    // CH7 управляет сервоприводом; CH8 задаёт ограничение тяговых DAC, при потере действует минимум.
    bool allChannelsValid = false;
};

class RadioInput {
public:
    // Инициализирует PWM-входы CH1-CH4/CH7 и UART2 для SBUS CH8.
    void begin();

    // Обновляет PWM-каналы и последний декодированный SBUS-кадр.
    RadioSnapshot read();

private:
    bool begun_ = false;
    uint8_t sbusBuffer_[SBUS_FRAME_LENGTH] = {0};
    uint8_t sbusBufferLength_ = 0;
    uint32_t sbusLastByteTimeUs_ = 0;
    uint32_t sbusLastFrameTimeUs_ = 0;
    uint32_t sbusLastPolarityChangeUs_ = 0;
    uint16_t sbusChannel8Raw_ = 0;
    bool sbusHasFrame_ = false;
    bool sbusRxInverted_ = true;
    bool sbusFailsafe_ = true;
    bool sbusFrameLost_ = true;
    SbusFrameLossMonitor sbusFrameLossMonitor_;

    void pollSbus();
};
