#include "relay_control.h"

#include <Arduino.h>

RelayController::RelayController(uint8_t leftPin, uint8_t rightPin,
                                 uint8_t brushPin, uint8_t actuatorPin,
                                 bool leftActiveLow, bool rightActiveLow,
                                 bool brushActiveLow, bool actuatorActiveLow,
                                 bool outputsEnabled,
                                 uint32_t trackDirectionDwellMs,
                                 float zeroThreshold)
    : leftPin_(leftPin),
      rightPin_(rightPin),
      brushPin_(brushPin),
      actuatorPin_(actuatorPin),
      leftActiveLow_(leftActiveLow),
      rightActiveLow_(rightActiveLow),
      brushActiveLow_(brushActiveLow),
      actuatorActiveLow_(actuatorActiveLow),
      outputsEnabled_(outputsEnabled),
      directionDwellMs_(trackDirectionDwellMs),
      zeroThreshold_(zeroThreshold) {}

void RelayController::writeRelay(uint8_t pin, bool reverse, bool activeLow) {
    const bool energized = outputsEnabled_ && reverse;
    const uint8_t inactiveLevel = activeLow ? HIGH : LOW;
    const uint8_t onLevel = activeLow ? LOW : HIGH;
    digitalWrite(pin, energized ? onLevel : inactiveLevel);
}

void RelayController::begin() {
    if (begun_) return;

    // Preload inactive levels before enabling output mode to reduce startup glitches.
    digitalWrite(leftPin_, leftActiveLow_ ? HIGH : LOW);
    digitalWrite(rightPin_, rightActiveLow_ ? HIGH : LOW);
    digitalWrite(brushPin_, brushActiveLow_ ? HIGH : LOW);
    digitalWrite(actuatorPin_, actuatorActiveLow_ ? HIGH : LOW);

    pinMode(leftPin_, OUTPUT);
    pinMode(rightPin_, OUTPUT);
    pinMode(brushPin_, OUTPUT);
    pinMode(actuatorPin_, OUTPUT);

    begun_ = true;
    forceInactive();
}

void RelayController::publishState(bool leftReady, bool rightReady,
                                   float leftCommand, float rightCommand,
                                   bool enabled) {
    state_.leftReverse = leftTrack_.isReverse();
    state_.rightReverse = rightTrack_.isReverse();
    state_.brushReverse = brushReverse_;
    state_.actuatorReverse = actuatorReverse_;
    state_.leftDirectionReady = leftReady;
    state_.rightDirectionReady = rightReady;
    state_.leftDriveCommand = leftReady ? leftCommand : 0.0f;
    state_.rightDriveCommand = rightReady ? rightCommand : 0.0f;
    state_.enabled = enabled;

    if (begun_) {
        writeRelay(leftPin_, state_.leftReverse, leftActiveLow_);
        writeRelay(rightPin_, state_.rightReverse, rightActiveLow_);
        writeRelay(brushPin_, state_.brushReverse, brushActiveLow_);
        writeRelay(actuatorPin_, state_.actuatorReverse, actuatorActiveLow_);
    }
}

RelayOutputState RelayController::update(float leftTarget, float rightTarget,
                                         float leftCurrent, float rightCurrent,
                                         bool brushReverseRequest,
                                         bool actuatorReverseRequest, bool actuatorAllowed,
                                         bool inputsValid, bool controlPermitted,
                                         uint32_t nowMs) {
    if (!begun_ || !outputsEnabled_ || !inputsValid || !controlPermitted) {
        forceInactive();
        return state_;
    }

    const bool leftReady = leftTrack_.update(
        leftTarget, leftCurrent, nowMs, directionDwellMs_, zeroThreshold_);
    const bool rightReady = rightTrack_.update(
        rightTarget, rightCurrent, nowMs, directionDwellMs_, zeroThreshold_);

    // BrushController changes its direction flag only after its stop dwell.
    brushReverse_ = brushReverseRequest;
    // SSR4 is reserved for the CH4 actuator reverse request. It is permitted
    // only after the actuator limits and power-stage interface are configured.
    actuatorReverse_ = actuatorAllowed && actuatorReverseRequest;
    publishState(leftReady, rightReady, leftCurrent, rightCurrent, true);
    return state_;
}

void RelayController::forceInactive() {
    leftTrack_.reset();
    rightTrack_.reset();
    brushReverse_ = false;
    actuatorReverse_ = false;

    state_.leftReverse = false;
    state_.rightReverse = false;
    state_.brushReverse = false;
    state_.actuatorReverse = false;
    state_.leftDirectionReady = false;
    state_.rightDirectionReady = false;
    state_.leftDriveCommand = 0.0f;
    state_.rightDriveCommand = 0.0f;
    state_.enabled = false;

    if (begun_) {
        writeRelay(leftPin_, false, leftActiveLow_);
        writeRelay(rightPin_, false, rightActiveLow_);
        writeRelay(brushPin_, false, brushActiveLow_);
        writeRelay(actuatorPin_, false, actuatorActiveLow_);
    }
}

RelayOutputState RelayController::getState() const {
    return state_;
}
