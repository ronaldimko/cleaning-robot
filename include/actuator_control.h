#pragma once

#include <stdint.h>

enum class ActuatorState : uint8_t {
    STOPPED,
    EXTENDING,
    RETRACTING,
    RAMP_DOWN,
    DIRECTION_DEADTIME,
    BLOCKED_SIGNAL,
    BLOCKED_GLOBAL_SAFETY,
    BLOCKED_LIMITS_NOT_CONFIGURED,
    BLOCKED_LIMIT,
    FAULT_BOTH_LIMITS
};

struct ActuatorCommand {
    uint8_t rpwm;
    uint8_t lpwm;
    bool enable;
    int8_t direction; // -1 = retract, 0 = stopped/deadtime, +1 = extend.
    bool valid;
    float requested;
    ActuatorState state;

    ActuatorCommand()
        : rpwm(0), lpwm(0), enable(false), direction(0), valid(false),
          requested(0.0f), state(ActuatorState::STOPPED) {}

    ActuatorCommand(uint8_t rpwmValue, uint8_t lpwmValue,
                    bool enableValue, int8_t directionValue, bool validValue,
                    float requestedValue, ActuatorState stateValue)
        : rpwm(rpwmValue), lpwm(lpwmValue), enable(enableValue),
          direction(directionValue), valid(validValue),
          requested(requestedValue), state(stateValue) {}
};

class ActuatorController {
public:
    explicit ActuatorController(float slewPerSecond = 1.0f,
                                uint32_t directionDeadtimeMs = 150,
                                float activationThreshold = 0.01f);

    // CH4: positive = extend, negative = retract, zero = stop.
    // Концевики передаются как логические признаки «предел достигнут».
    // controlPermitted=false блокирует расчёт при неготовой общей защите.
    // direction в результате показывает выбранное направление даже при PWM=0.
    ActuatorCommand update(float channelValue,
                           uint32_t nowMs,
                           bool inputValid,
                           bool limitsValid,
                           bool extendLimitActive,
                           bool retractLimitActive,
                           bool controlPermitted = true);

    void reset();
    float getSpeed() const;
    ActuatorState getState() const;

private:
    float slewPerSecond_;
    uint32_t directionDeadtimeMs_;
    float activationThreshold_;

    float currentSpeed_ = 0.0f;
    int8_t activeDirection_ = 0;
    int8_t pendingDirection_ = 0;
    ActuatorState state_ = ActuatorState::STOPPED;
    uint32_t stateSinceMs_ = 0;
    uint32_t lastUpdateMs_ = 0;
    bool initialized_ = false;

    float approach(float current, float target, float maxDelta) const;
    ActuatorCommand makeCommand(bool valid, float requested) const;
};
