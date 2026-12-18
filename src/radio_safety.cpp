#include "radio_safety.h"

#include <math.h>

RadioSafetySupervisor::RadioSafetySupervisor(float neutralThreshold,
                                             uint32_t neutralHoldMs)
    : neutralThreshold_(neutralThreshold),
      neutralHoldMs_(neutralHoldMs) {
    if (!isfinite(neutralThreshold_) ||
        neutralThreshold_ < 0.0f || neutralThreshold_ >= 1.0f) {
        neutralThreshold_ = 0.08f;
    }
}

bool RadioSafetySupervisor::allNeutral(float ch1, float ch2,
                                       float ch3, float ch4) const {
    return isfinite(ch1) && isfinite(ch2) &&
           isfinite(ch3) && isfinite(ch4) &&
           fabsf(ch1) <= neutralThreshold_ &&
           fabsf(ch2) <= neutralThreshold_ &&
           fabsf(ch3) <= neutralThreshold_ &&
           fabsf(ch4) <= neutralThreshold_;
}

RadioSafetyStatus RadioSafetySupervisor::update(float ch1, float ch2,
                                                 float ch3, float ch4,
                                                 bool allRequiredInputsValid,
                                                 bool calibrationReady,
                                                 uint32_t nowMs) {
    RadioSafetyStatus result;

    const bool valuesInRange =
        isfinite(ch1) && isfinite(ch2) && isfinite(ch3) && isfinite(ch4) &&
        ch1 >= -1.0f && ch1 <= 1.0f &&
        ch2 >= -1.0f && ch2 <= 1.0f &&
        ch3 >= -1.0f && ch3 <= 1.0f &&
        ch4 >= -1.0f && ch4 <= 1.0f;

    const bool inputsValid =
        allRequiredInputsValid && calibrationReady && valuesInRange;
    result.inputsValid = inputsValid;

    if (!calibrationReady) {
        state_ = RadioSafetyState::WAIT_FOR_VALID_INPUTS;
        neutralTimerActive_ = false;
        result.state = state_;
        return result;
    }

    if (!inputsValid) {
        // Потеря входов после разрешения немедленно снимает ARM.
        // До первого разрешения остаёмся в ожидании достоверных сигналов.
        state_ = state_ == RadioSafetyState::ARMED
                     ? RadioSafetyState::SIGNAL_LOST
                     : RadioSafetyState::WAIT_FOR_VALID_INPUTS;
        neutralTimerActive_ = false;
        result.state = state_;
        return result;
    }

    result.neutral = allNeutral(ch1, ch2, ch3, ch4);

    // После ARM обычное движение органов управления разрешено.
    // Только потеря валидного сигнала выше переводит систему в SIGNAL_LOST.
    if (state_ == RadioSafetyState::ARMED) {
        result.state = state_;
        result.armed = true;
        return result;
    }

    if (!result.neutral) {
        // После потери сигнала/ручного reset сначала нужна устойчивая нейтраль.
        neutralTimerActive_ = false;
        state_ = RadioSafetyState::WAIT_FOR_NEUTRAL;
        result.state = state_;
        return result;
    }

    if (!neutralTimerActive_) {
        neutralTimerActive_ = true;
        neutralSinceMs_ = nowMs;
        state_ = RadioSafetyState::ARMING_NEUTRAL;
    }

    result.neutralStableMs = nowMs - neutralSinceMs_;
    if (result.neutralStableMs >= neutralHoldMs_) {
        state_ = RadioSafetyState::ARMED;
        result.armed = true;
    }

    result.state = state_;
    return result;
}

void RadioSafetySupervisor::reset() {
    // После reset, как и при первом старте, требуется устойчивая нейтраль.
    state_ = RadioSafetyState::WAIT_FOR_VALID_INPUTS;
    neutralSinceMs_ = 0;
    neutralTimerActive_ = false;
}

bool RadioSafetySupervisor::isArmed() const {
    return state_ == RadioSafetyState::ARMED;
}

BrushRadioSafetyGate::BrushRadioSafetyGate(float neutralThreshold,
                                           uint32_t neutralHoldMs)
    : neutralThreshold_(neutralThreshold),
      neutralHoldMs_(neutralHoldMs) {
    if (!isfinite(neutralThreshold_) ||
        neutralThreshold_ < 0.0f || neutralThreshold_ >= 1.0f) {
        neutralThreshold_ = 0.08f;
    }
}

bool BrushRadioSafetyGate::update(bool sbusLinkValid,
                                  bool persistentSbusFrameLoss,
                                  bool brushInputValid,
                                  float brushInput,
                                  uint32_t nowMs) {
    const bool inputsUsable =
        sbusLinkValid && !persistentSbusFrameLoss && brushInputValid &&
        isfinite(brushInput) && brushInput >= -1.0f && brushInput <= 1.0f;

    if (!inputsUsable) {
        inhibited_ = true;
        neutralTimerActive_ = false;
        return false;
    }

    if (!inhibited_) {
        return true;
    }

    // Never re-enable a brush while the switch is still commanding motion.
    if (fabsf(brushInput) > neutralThreshold_) {
        neutralTimerActive_ = false;
        return false;
    }

    if (!neutralTimerActive_) {
        neutralTimerActive_ = true;
        neutralSinceMs_ = nowMs;
    }

    if (nowMs - neutralSinceMs_ < neutralHoldMs_) {
        return false;
    }

    inhibited_ = false;
    neutralTimerActive_ = false;
    return true;
}

void BrushRadioSafetyGate::reset() {
    inhibited_ = true;
    neutralTimerActive_ = false;
    neutralSinceMs_ = 0;
}

bool BrushRadioSafetyGate::isInhibited() const {
    return inhibited_;
}
