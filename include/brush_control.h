#pragma once

#include <stdint.h>

enum class BrushState : uint8_t {
    IDLE,
    RUNNING,
    RAMPING_DOWN_FOR_REVERSAL,
    STOP_DWELL,
    CONTACT_SETTLE
};

struct BrushCommand {
    float speed;          // Модуль команды скорости: 0.0 ... 1.0
    bool reverse;          // Запрошенное состояние направления реверса SSR3
    BrushState state;
    bool valid;

    BrushCommand()
        : speed(0.0f), reverse(false), state(BrushState::IDLE), valid(false) {}

    BrushCommand(float speedValue, bool reverseValue,
                 BrushState stateValue, bool validValue)
        : speed(speedValue), reverse(reverseValue),
          state(stateValue), valid(validValue) {}
};

// GPIO18 is a digital enable: neutral CH3 must switch it off immediately,
// regardless of any residual software speed remaining during ramp-down.
bool brushEnableRequested(const BrushCommand& command,
                          bool radioPermitted,
                          bool switchActive,
                          float activationThreshold);

class BrushController {
public:
    explicit BrushController(float slewPerSecond = 0.8f,
                             uint32_t stopDwellMs = 1000,
                             uint32_t contactSettleMs = 250,
                             float activationThreshold = 0.01f);

    // CH3: положительная команда = основное направление,
    // отрицательная = обратное направление, около нуля = остановка.
    // Это программная модель направления; реальное назначение полярности
    // подтверждается по паспорту контроллера щётки.
    BrushCommand update(float channelValue, uint32_t nowMs, bool inputValid);

    void reset();
    float getSpeed() const;

private:
    float slewPerSecond_;
    uint32_t stopDwellMs_;
    uint32_t contactSettleMs_;
    float activationThreshold_;

    float currentSpeed_ = 0.0f;
    bool reverse_ = false;
    BrushState state_ = BrushState::IDLE;
    uint32_t stateSinceMs_ = 0;
    uint32_t lastUpdateMs_ = 0;
    bool initialized_ = false;

    float approach(float current, float target, float maxDelta) const;
    void updateRamp(float targetSpeed, uint32_t nowMs);
    BrushCommand makeCommand(bool valid) const;
};
