#pragma once

#include <stdint.h>

struct DriveCommand {
    float left;
    float right;
    bool valid;

    DriveCommand() : left(0.0f), right(0.0f), valid(false) {}
    DriveCommand(float leftValue, float rightValue, bool isValid)
        : left(leftValue), right(rightValue), valid(isValid) {}
};

class DriveMixer {
public:
    // Tank Mixing: L = throttle + steering; R = throttle - steering.
    // Выходы нормализуются общим коэффициентом в диапазон [-1; +1].
    static DriveCommand mix(float throttle, float steering);
};

class DriveController {
public:
    explicit DriveController(float slewPerSecond = 0.8f);

    // При invalid входе команды немедленно сбрасываются в ноль.
    // При корректном входе применяется ограничение скорости изменения команды.
    DriveCommand update(float throttle,
                        float steering,
                        uint32_t nowMs,
                        bool inputValid);

    void reset();
    void setSlewPerSecond(float slewPerSecond);

private:
    float slewPerSecond_;
    float currentLeft_ = 0.0f;
    float currentRight_ = 0.0f;
    uint32_t lastUpdateMs_ = 0;
    bool initialized_ = false;

    static float approach(float current, float target, float maxDelta);
};
