#include "actuator_control.h"

#include <math.h>

namespace {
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

float ActuatorController::approach(float current, float target,
                                   float maxDelta) const {
    const float difference = target - current;
    if (difference > maxDelta) return current + maxDelta;
    if (difference < -maxDelta) return current - maxDelta;
    return target;
}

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

    // Structural interlock: never return non-zero PWM on both bridge inputs.
    if (rpwm > 0) lpwm = 0;
    if (lpwm > 0) rpwm = 0;

    return ActuatorCommand{rpwm, lpwm, pwm > 0, activeDirection_,
                           valid, requested, state_};
}

ActuatorCommand ActuatorController::update(float channelValue,
                                           uint32_t nowMs,
                                           bool inputValid,
                                           bool limitsValid,
                                           bool extendLimitActive,
                                           bool retractLimitActive,
                                           bool controlPermitted) {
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

    if (extendLimitActive && retractLimitActive) {
        reset();
        state_ = ActuatorState::FAULT_BOTH_LIMITS;
        lastUpdateMs_ = nowMs;
        initialized_ = true;
        return makeCommand(false, requested);
    }

    const int8_t requestedDirection =
        directionOf(channelValue, activationThreshold_);

    // A limit hit blocks movement further into that limit immediately,
    // while movement away from the active limit remains possible.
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
    const uint32_t boundedElapsedMs = elapsedMs > 100U ? 100U : elapsedMs;
    const float maxDelta = slewPerSecond_ *
                           (static_cast<float>(boundedElapsedMs) / 1000.0f);

    if (state_ == ActuatorState::DIRECTION_DEADTIME) {
        if (requestedDirection == 0) {
            pendingDirection_ = 0;
            activeDirection_ = 0;
            currentSpeed_ = 0.0f;
            state_ = ActuatorState::STOPPED;
            return makeCommand(true, requested);
        }

        if (requestedDirection != pendingDirection_) {
            pendingDirection_ = requestedDirection;
            stateSinceMs_ = nowMs;
            return makeCommand(true, requested);
        }

        if (nowMs - stateSinceMs_ < directionDeadtimeMs_) {
            return makeCommand(true, requested);
        }

        activeDirection_ = pendingDirection_;
        pendingDirection_ = 0;
        state_ = ActuatorState::STOPPED;
        // Do not ramp in the same update that completes the deadtime.
        lastUpdateMs_ = nowMs;
        return makeCommand(true, requested);
    }

    if (requestedDirection != 0 && activeDirection_ != 0 &&
        requestedDirection != activeDirection_) {
        currentSpeed_ = approach(currentSpeed_, 0.0f, maxDelta);
        if (currentSpeed_ <= 0.0001f) {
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

    if (requestedDirection == 0) {
        currentSpeed_ = approach(currentSpeed_, 0.0f, maxDelta);
        if (currentSpeed_ <= 0.0001f) {
            currentSpeed_ = 0.0f;
            activeDirection_ = 0;
            state_ = ActuatorState::STOPPED;
        } else {
            state_ = ActuatorState::RAMP_DOWN;
        }
        return makeCommand(true, requested);
    }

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
