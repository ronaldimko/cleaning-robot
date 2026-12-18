#pragma once

#include <stdint.h>

enum class RadioSafetyState : uint8_t {
    WAIT_FOR_VALID_INPUTS,
    WAIT_FOR_NEUTRAL,
    ARMING_NEUTRAL,
    ARMED,
    SIGNAL_LOST
};

struct RadioSafetyStatus {
    RadioSafetyState state;
    bool armed;
    bool inputsValid;
    bool neutral;
    uint32_t neutralStableMs;

    RadioSafetyStatus()
        : state(RadioSafetyState::WAIT_FOR_VALID_INPUTS),
          armed(false), inputsValid(false), neutral(false),
          neutralStableMs(0) {}
};

class RadioSafetySupervisor {
public:
    explicit RadioSafetySupervisor(float neutralThreshold = 0.08f,
                                   uint32_t neutralHoldMs = 250);

    RadioSafetyStatus update(float ch1, float ch2, float ch3, float ch4,
                             bool allRequiredInputsValid,
                             bool calibrationReady,
                             uint32_t nowMs);

    void reset();
    bool isArmed() const;

private:
    float neutralThreshold_;
    uint32_t neutralHoldMs_;
    RadioSafetyState state_ = RadioSafetyState::WAIT_FOR_VALID_INPUTS;
    uint32_t neutralSinceMs_ = 0;
    bool neutralTimerActive_ = false;
    bool allNeutral(float ch1, float ch2, float ch3, float ch4) const;
};

// Independent safety gate for the brush. A sustained SBUS frame-loss condition
// turns the brush off without unnecessarily stopping the drive outputs. It
// only releases after the radio is healthy and CH3 has remained neutral.
class BrushRadioSafetyGate {
public:
    explicit BrushRadioSafetyGate(float neutralThreshold = 0.08f,
                                  uint32_t neutralHoldMs = 250);

    bool update(bool sbusLinkValid,
                bool persistentSbusFrameLoss,
                bool brushInputValid,
                float brushInput,
                uint32_t nowMs);

    void reset();
    bool isInhibited() const;

private:
    float neutralThreshold_;
    uint32_t neutralHoldMs_;
    bool inhibited_ = true;
    bool neutralTimerActive_ = false;
    uint32_t neutralSinceMs_ = 0;
};
