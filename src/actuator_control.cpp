#include "actuator_control.h"

#include <math.h>

namespace {
constexpr float STOP_EPSILON = 0.0001f;
constexpr uint32_t MAX_CONTROL_STEP_MS = 100U;

// Направление движения после применения мёртвой зоны CH4.
int8_t directionOf(float value, float threshold) {
    if (value > threshold) return 1;
    if (value < -threshold) return -1;
    return 0;
}
}

ActuatorController::ActuatorController(float slewPerSecond,
                                       uint32_t directionDeadtimeMs,
                                       float activationThreshold)
    : slewPerSecond_(slewPerSecond),
      directionDeadtimeMs_(directionDeadtimeMs),
      activationThreshold_(activationThreshold) {
    if (!isfinite(slewPerSecond_) || slewPerSecond_ <= 0.0f) {
        slewPerSecond_ = 1.0f;
    }

    if (!isfinite(activationThreshold_) ||
        activationThreshold_ < 0.0f || activationThreshold_ >= 1.0f) {
        activationThreshold_ = 0.01f;
    }
}

// Изменяет скорость не быстрее заданного шага.
float ActuatorController::approach(float current, float target,
                                   float maxDelta) const {
    const float difference = target - current;

    if (difference > maxDelta) return current + maxDelta;
    if (difference < -maxDelta) return current - maxDelta;
    return target;
}

// Формирует PWM только для одного плеча. direction сохраняется отдельно,
// чтобы SSR4 мог выбрать направление до появления ненулевого PWM.
ActuatorCommand ActuatorController::makeCommand(bool valid,
                                                float requested) const {
    const float boundedSpeed = currentSpeed_ < 0.0f ? 0.0f
                               : currentSpeed_ > 1.0f ? 1.0f
                               : currentSpeed_;
    const uint8_t pwm = static_cast<uint8_t>(boundedSpeed * 255.0f + 0.5f);

    uint8_t rpwm = 0;
    uint8_t lpwm = 0;

    if (activeDirection_ > 0) {
        rpwm = pwm;
    } else if (activeDirection_ < 0) {
        lpwm = pwm;
    }

    // Защитная проверка: RPWM и LPWM не могут быть активны одновременно.
    if (rpwm > 0) lpwm = 0;
    if (lpwm > 0) rpwm = 0;

    return ActuatorCommand{
        rpwm, lpwm, pwm > 0, activeDirection_, valid, requested, state_
    };
}

ActuatorCommand ActuatorController::update(float channelValue,
                                           uint32_t nowMs,
                                           bool inputValid,
                                           bool limitsValid,
                                           bool extendLimitActive,
                                           bool retractLimitActive,
                                           bool controlPermitted) {
    // Сначала проверить источник команды и общую блокировку.
    if (!inputValid || !isfinite(channelValue) ||
        channelValue < -1.0f || channelValue > 1.0f) {
        reset();
        state_ = ActuatorState::BLOCKED_SIGNAL;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false, 0.0f);
    }

    const float requested = channelValue;

    if (!controlPermitted) {
        reset();
        state_ = ActuatorState::BLOCKED_GLOBAL_SAFETY;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false, requested);
    }

    if (!limitsValid) {
        reset();
        state_ = ActuatorState::BLOCKED_LIMITS_NOT_CONFIGURED;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false, requested);
    }

    // Одновременный сигнал двух концевиков означает неисправность цепи.
    if (extendLimitActive && retractLimitActive) {
        reset();
        state_ = ActuatorState::FAULT_BOTH_LIMITS;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false, requested);
    }

    const int8_t requestedDirection =
        directionOf(channelValue, activationThreshold_);

    // Запретить только движение дальше в активный концевик.
    if ((requestedDirection > 0 && extendLimitActive) ||
        (requestedDirection < 0 && retractLimitActive)) {
        reset();
        state_ = ActuatorState::BLOCKED_LIMIT;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(true, requested);
    }

    if (!initialized_) {
        initialized_ = true;
        lastUpdateMs_ = nowMs;
        stateSinceMs_ = nowMs;
    }

    const uint32_t elapsedMs = nowMs - lastUpdateMs_;
    lastUpdateMs_ = nowMs;

    // Ограничить интервал расчёта после задержек loop().
    const uint32_t stepMs =
        elapsedMs > MAX_CONTROL_STEP_MS ? MAX_CONTROL_STEP_MS : elapsedMs;
    const float maxDelta =
        slewPerSecond_ * (static_cast<float>(stepMs) / 1000.0f);

    // Во время паузы направление равно нулю, PWM на обоих входах выключен.
    if (state_ == ActuatorState::DIRECTION_DEADTIME) {
        if (requestedDirection == 0) {
            pendingDirection_ = 0;
            activeDirection_ = 0;
            currentSpeed_ = 0.0f;
            state_ = ActuatorState::STOPPED;
            return makeCommand(true, requested);
        }

        // Новая команда направления перезапускает выдержку.
        if (requestedDirection != pendingDirection_) {
            pendingDirection_ = requestedDirection;
            stateSinceMs_ = nowMs;
            return makeCommand(true, requested);
        }

        if (nowMs - stateSinceMs_ < directionDeadtimeMs_) {
            return makeCommand(true, requested);
        }

        // Выбрать новое направление с нулевой скоростью.
        // SSR4 сможет переключиться до роста PWM на следующем цикле.
        activeDirection_ = pendingDirection_;
        pendingDirection_ = 0;
        state_ = ActuatorState::STOPPED;
        lastUpdateMs_ = nowMs;
        return makeCommand(true, requested);
    }

    // Смена направления: сначала плавно довести скорость до нуля.
    if (requestedDirection != 0 &&
        activeDirection_ != 0 &&
        requestedDirection != activeDirection_) {
        currentSpeed_ = approach(currentSpeed_, 0.0f, maxDelta);

        if (currentSpeed_ <= STOP_EPSILON) {
            currentSpeed_ = 0.0f;
            pendingDirection_ = requestedDirection;
            activeDirection_ = 0;
            state_ = ActuatorState::DIRECTION_DEADTIME;
            stateSinceMs_ = nowMs;
        } else {
            state_ = ActuatorState::RAMP_DOWN;
        }

        return makeCommand(true, requested);
    }

    // Нейтраль: плавно остановить актуатор и сбросить выбранное направление.
    if (requestedDirection == 0) {
        currentSpeed_ = approach(currentSpeed_, 0.0f, maxDelta);

        if (currentSpeed_ <= STOP_EPSILON) {
            currentSpeed_ = 0.0f;
            activeDirection_ = 0;
            state_ = ActuatorState::STOPPED;
        } else {
            state_ = ActuatorState::RAMP_DOWN;
        }

        return makeCommand(true, requested);
    }

    // Запуск из остановленного состояния не требует паузы между направлениями.
    if (activeDirection_ == 0) {
        activeDirection_ = requestedDirection;
    }

    currentSpeed_ = approach(currentSpeed_, fabsf(channelValue), maxDelta);
    state_ = activeDirection_ > 0
                 ? ActuatorState::EXTENDING
                 : ActuatorState::RETRACTING;

    return makeCommand(true, requested);
}

void ActuatorController::reset() {
    currentSpeed_ = 0.0f;
    activeDirection_ = 0;
    pendingDirection_ = 0;
    state_ = ActuatorState::STOPPED;
    stateSinceMs_ = 0;
    lastUpdateMs_ = 0;
    initialized_ = false;
}

float ActuatorController::getSpeed() const {
    return currentSpeed_;
}

ActuatorState ActuatorController::getState() const {
    return state_;
}
