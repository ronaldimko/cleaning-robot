#include "drive_control.h"

#include <math.h>

namespace {
float clampUnit(float value) {
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

bool isValidUnit(float value) {
    return isfinite(value) && value >= -1.0f && value <= 1.0f;
}
}

DriveCommand DriveMixer::mix(float throttle, float steering) {
    DriveCommand result;

    if (!isValidUnit(throttle) || !isValidUnit(steering)) {
        return result;
    }

    // Tank mixing: L = T + S, R = T - S.
    float left = throttle + steering;
    float right = throttle - steering;

    // Общая нормализация сохраняет соотношение L/R и не превышает ±1.
    const float scale = fmaxf(1.0f, fmaxf(fabsf(left), fabsf(right)));
    left /= scale;
    right /= scale;

    result.left = clampUnit(left);
    result.right = clampUnit(right);
    result.valid = true;
    return result;
}

DriveController::DriveController(float slewPerSecond)
    : slewPerSecond_(slewPerSecond) {
    if (!isfinite(slewPerSecond_) || slewPerSecond_ <= 0.0f) {
        slewPerSecond_ = 0.8f;
    }
}

float DriveController::approach(float current, float target, float maxDelta) {
    const float difference = target - current;

    if (difference > maxDelta) return current + maxDelta;
    if (difference < -maxDelta) return current - maxDelta;
    return target;
}

DriveCommand DriveController::update(float throttle,
                                     float steering,
                                     uint32_t nowMs,
                                     bool inputValid) {
    if (!inputValid) {
        reset();
        lastUpdateMs_ = nowMs;
        return DriveCommand{0.0f, 0.0f, false};
    }

    const DriveCommand target = DriveMixer::mix(throttle, steering);
    if (!target.valid) {
        reset();
        lastUpdateMs_ = nowMs;
        return DriveCommand{0.0f, 0.0f, false};
    }

    if (!initialized_) {
        initialized_ = true;
        lastUpdateMs_ = nowMs;
        currentLeft_ = 0.0f;
        currentRight_ = 0.0f;
    }

    const uint32_t elapsedMs = nowMs - lastUpdateMs_;
    lastUpdateMs_ = nowMs;

    // Не компенсировать длинную паузу резким скачком задания.
    const uint32_t stepMs = elapsedMs > 100U ? 100U : elapsedMs;
    const float maxDelta =
        slewPerSecond_ * (static_cast<float>(stepMs) / 1000.0f);

    currentLeft_ = approach(currentLeft_, target.left, maxDelta);
    currentRight_ = approach(currentRight_, target.right, maxDelta);

    return DriveCommand{currentLeft_, currentRight_, true};
}

void DriveController::reset() {
    currentLeft_ = 0.0f;
    currentRight_ = 0.0f;
    initialized_ = false;
}

void DriveController::setSlewPerSecond(float slewPerSecond) {
    if (isfinite(slewPerSecond) && slewPerSecond > 0.0f) {
        slewPerSecond_ = slewPerSecond;
    }
}
