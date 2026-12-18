#include "brush_control.h"

#include <math.h>

namespace {
constexpr float EPSILON = 0.0001f;
constexpr float MAX_SPEED = 1.0f;
constexpr uint32_t MAX_CONTROL_INTERVAL_MS = 100U;

float clampSpeed(float value) {
    if (value < 0.0f) return 0.0f;
    if (value > MAX_SPEED) return MAX_SPEED;
    return value;
}
}

bool brushEnableRequested(const BrushCommand& command,
                          bool radioPermitted,
                          bool switchActive,
                          float activationThreshold) {
    if (!radioPermitted || !switchActive || !command.valid ||
        !isfinite(command.speed) || !isfinite(activationThreshold) ||
        activationThreshold < 0.0f || activationThreshold >= 1.0f) {
        return false;
    }

    return fabsf(command.speed) > activationThreshold;
}

BrushController::BrushController(float slewPerSecond,
                                 uint32_t stopDwellMs,
                                 uint32_t contactSettleMs,
                                 float activationThreshold)
    : slewPerSecond_(slewPerSecond),
      stopDwellMs_(stopDwellMs),
      contactSettleMs_(contactSettleMs),
      activationThreshold_(activationThreshold) {

    if (!isfinite(slewPerSecond_) || slewPerSecond_ <= 0.0f) {
        slewPerSecond_ = 0.8f;
    }
    if (!isfinite(activationThreshold_) ||
        activationThreshold_ < 0.0f || activationThreshold_ >= 1.0f) {
        activationThreshold_ = 0.01f;
    }
}

float BrushController::approach(float current, float target, float maxDelta) const {
    const float difference = target - current;
    if (difference > maxDelta) return current + maxDelta;
    if (difference < -maxDelta) return current - maxDelta;
    return target;
}

void BrushController::updateRamp(float targetSpeed, uint32_t nowMs) {
    if (!initialized_) {
        initialized_ = true;
        lastUpdateMs_ = nowMs;
    }

    const uint32_t elapsedMs = nowMs - lastUpdateMs_;
    lastUpdateMs_ = nowMs;

    const uint32_t boundedElapsedMs =
        elapsedMs > MAX_CONTROL_INTERVAL_MS ? MAX_CONTROL_INTERVAL_MS : elapsedMs;
    const float maxDelta = slewPerSecond_ *
                           (static_cast<float>(boundedElapsedMs) / 1000.0f);

    currentSpeed_ = clampSpeed(
        approach(currentSpeed_, clampSpeed(targetSpeed), maxDelta));
}

BrushCommand BrushController::makeCommand(bool valid) const {
    return BrushCommand{currentSpeed_, reverse_, state_, valid};
}

BrushCommand BrushController::update(float channelValue,
                                     uint32_t nowMs,
                                     bool inputValid) {
    if (!inputValid || !isfinite(channelValue) ||
        channelValue < -1.0f || channelValue > 1.0f) {
        // Логический аварийный сброс. Это ещё не физический останов двигателя:
        // выход ЦАП будет интегрирован после подтверждения его интерфейса.
        currentSpeed_ = 0.0f;
        state_ = BrushState::IDLE;
        reverse_ = false;
        stateSinceMs_ = nowMs;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false);
    }

    if (!initialized_) {
        initialized_ = true;
        lastUpdateMs_ = nowMs;
    }

    const bool neutral = fabsf(channelValue) <= activationThreshold_;
    const bool requestedReverse = channelValue < -activationThreshold_;
    const float requestedSpeed = neutral ? 0.0f : fabsf(channelValue);

    switch (state_) {
        case BrushState::IDLE:
        case BrushState::RUNNING:
            if (neutral) {
                // Нейтраль всегда означает остановку и возврат SSR3 в прямое/неактивное состояние.
                // Сначала снижаем расчётную скорость до нуля, затем отключаем реле реверса.
                state_ = BrushState::IDLE;
                updateRamp(0.0f, nowMs);
                if (currentSpeed_ <= EPSILON) {
                    currentSpeed_ = 0.0f;
                    reverse_ = false;
                }
            } else if (requestedReverse != reverse_) {
                state_ = BrushState::RAMPING_DOWN_FOR_REVERSAL;
                updateRamp(0.0f, nowMs);
                if (currentSpeed_ <= EPSILON) {
                    currentSpeed_ = 0.0f;
                    state_ = BrushState::STOP_DWELL;
                    stateSinceMs_ = nowMs;
                }
            } else {
                state_ = BrushState::RUNNING;
                updateRamp(requestedSpeed, nowMs);
            }
            break;

        case BrushState::RAMPING_DOWN_FOR_REVERSAL:
            // Если оператор вернул CH3 в текущее направление до переключения,
            // отменяем реверс и продолжаем работу в прежнем направлении.
            if (neutral) {
                // Отмена ожидающего реверса: плавно довести скорость до нуля,
                // после чего обязательно снять направление SSR3.
                updateRamp(0.0f, nowMs);
                if (currentSpeed_ <= EPSILON) {
                    currentSpeed_ = 0.0f;
                    reverse_ = false;
                    state_ = BrushState::IDLE;
                }
                break;
            }
            if (requestedReverse == reverse_) {
                state_ = BrushState::RUNNING;
                updateRamp(requestedSpeed, nowMs);
                break;
            }

            updateRamp(0.0f, nowMs);
            if (currentSpeed_ <= EPSILON) {
                currentSpeed_ = 0.0f;
                state_ = BrushState::STOP_DWELL;
                stateSinceMs_ = nowMs;
            }
            break;

        case BrushState::STOP_DWELL:
            if (neutral) {
                // Нейтраль отменяет ожидающий реверс и оставляет SSR3 выключенным.
                state_ = BrushState::IDLE;
                currentSpeed_ = 0.0f;
                reverse_ = false;
            } else if (requestedReverse == reverse_) {
                // Оператор отменил реверс, вернув CH3 в текущее направление.
                state_ = BrushState::RUNNING;
                updateRamp(requestedSpeed, nowMs);
            } else {
                currentSpeed_ = 0.0f;
                if ((nowMs - stateSinceMs_) >= stopDwellMs_) {
                    reverse_ = requestedReverse;
                    state_ = BrushState::CONTACT_SETTLE;
                    stateSinceMs_ = nowMs;
                }
            }
            break;

        case BrushState::CONTACT_SETTLE:
            currentSpeed_ = 0.0f;
            if (neutral) {
                // Если оператор вернул стик в ноль во время выдержки контактов,
                // немедленно отменяем реверс: скорость уже нулевая.
                reverse_ = false;
                state_ = BrushState::IDLE;
                lastUpdateMs_ = nowMs;
            } else if ((nowMs - stateSinceMs_) >= contactSettleMs_) {
                state_ = BrushState::IDLE;
                lastUpdateMs_ = nowMs;
            }
            break;
    }

    // После окончания выдержки контактов скорость начнёт расти на следующем цикле.
    return makeCommand(true);
}

void BrushController::reset() {
    currentSpeed_ = 0.0f;
    state_ = BrushState::IDLE;
    stateSinceMs_ = 0;
    lastUpdateMs_ = 0;
    initialized_ = false;
    // После сброса RelayController переводит SSR3 в неактивное положение,
    // поэтому внутреннее направление синхронизируется с тем же состоянием.
    reverse_ = false;
}

float BrushController::getSpeed() const {
    return currentSpeed_;
}

