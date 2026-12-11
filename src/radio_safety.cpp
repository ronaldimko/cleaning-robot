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
                                                 bool allPwmChannelsValid,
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
        allPwmChannelsValid && calibrationReady && valuesInRange;
    result.inputsValid = inputsValid;

    if (!calibrationReady) {
        state_ = RadioSafetyState::WAIT_FOR_VALID_INPUTS;
        neutralTimerActive_ = false;
        result.state = state_;
        return result;
    }

    if (!inputsValid) {
        // При самом первом включении ожидаем появления валидных PWM,
        // но после уже разрешённого управления потеря сигнала блокирует выходы.
        state_ = startupPending_
                     ? RadioSafetyState::WAIT_FOR_VALID_INPUTS
                     : RadioSafetyState::SIGNAL_LOST;
        neutralTimerActive_ = false;
        result.state = state_;
        return result;
    }

    result.neutral = allNeutral(ch1, ch2, ch3, ch4);

    // Первый запуск: как только загружена калибровка и получены
    // корректные PWM всех каналов, разрешаем управление без ожидания нейтрали.
    // После этого потеря сигнала или ручной reset требуют повторного подтверждения.
    if (startupPending_) {
        startupPending_ = false;
        state_ = RadioSafetyState::ARMED;
        result.state = state_;
        result.armed = true;
        return result;
    }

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
    // Программный reset (например, изменение калибровки) не считается
    // первым запуском: после него повторно требуется нейтраль.
    startupPending_ = false;
    state_ = RadioSafetyState::WAIT_FOR_VALID_INPUTS;
    neutralSinceMs_ = 0;
    neutralTimerActive_ = false;
}

bool RadioSafetySupervisor::isArmed() const {
    return state_ == RadioSafetyState::ARMED;
}
