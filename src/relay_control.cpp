#include "relay_control.h"

#include <math.h>

RelayController::RelayController(uint8_t leftPin, uint8_t rightPin,
                                 uint8_t brushPin,
                                 bool leftActiveLow, bool rightActiveLow,
                                 bool brushActiveLow, bool outputsEnabled,
                                 uint32_t trackDirectionDwellMs,
                                 float zeroThreshold)
    : leftPin_(leftPin),
      rightPin_(rightPin),
      brushPin_(brushPin),
      leftActiveLow_(leftActiveLow),
      rightActiveLow_(rightActiveLow),
      brushActiveLow_(brushActiveLow),
      outputsEnabled_(outputsEnabled),
      directionDwellMs_(trackDirectionDwellMs),
      zeroThreshold_(zeroThreshold) {
    if (!isfinite(zeroThreshold_) || zeroThreshold_ < 0.0f ||
        zeroThreshold_ >= 1.0f) {
        zeroThreshold_ = 0.01f;
    }
}

void RelayController::writeRelay(uint8_t pin, bool reverse, bool activeLow) {
    const bool energized = outputsEnabled_ && reverse;
    const uint8_t activeLevel = activeLow ? LOW : HIGH;
    const uint8_t inactiveLevel = activeLow ? HIGH : LOW;
    // Write output latch first; avoid an unintended pulse during pinMode().
    digitalWrite(pin, energized ? activeLevel : inactiveLevel);
}

void RelayController::begin() {
    if (begun_) return;

    // Set the inactive output latch before switching each pin to OUTPUT.
    digitalWrite(leftPin_, leftActiveLow_ ? HIGH : LOW);
    digitalWrite(rightPin_, rightActiveLow_ ? HIGH : LOW);
    digitalWrite(brushPin_, brushActiveLow_ ? HIGH : LOW);

    pinMode(leftPin_, OUTPUT);
    pinMode(rightPin_, OUTPUT);
    pinMode(brushPin_, OUTPUT);

    begun_ = true;
    forceInactive();
}

bool RelayController::updateTrack(TrackDirection& track, float target,
                                  float current, uint32_t nowMs) {
    if (!isfinite(target) || !isfinite(current) ||
        target < -1.0f || target > 1.0f ||
        current < -1.0f || current > 1.0f) {
        track.switching = false;
        return false;
    }

    // A neutral target keeps the last direction; it must not request forward
    // merely because the speed command is returning to zero.
    if (fabsf(target) <= zeroThreshold_) {
        track.switching = false;
        return true;
    }

    const bool requestedReverse = target < -zeroThreshold_;
    if (requestedReverse == track.reverse) {
        track.switching = false;
        return true;
    }

    if (!track.switching) {
        if (fabsf(current) > zeroThreshold_) {
            return false;
        }
        track.switching = true;
        track.pendingReverse = requestedReverse;
        track.switchStartedMs = nowMs;
        return false;
    }

    if (requestedReverse != track.pendingReverse) {
        track.switching = false;
        return false;
    }

    if (fabsf(current) > zeroThreshold_) {
        // Any residual motion command restarts the dwell timer.
        track.switchStartedMs = nowMs;
        return false;
    }

    if (nowMs - track.switchStartedMs < directionDwellMs_) {
        return false;
    }

    track.reverse = track.pendingReverse;
    track.switching = false;
    return true;
}

void RelayController::publishState(bool leftReady, bool rightReady,
                                   float leftCommand, float rightCommand,
                                   bool enabled) {
    state_.leftReverse = leftTrack_.reverse;
    state_.rightReverse = rightTrack_.reverse;
    state_.brushReverse = brushReverse_;
    state_.leftDirectionReady = leftReady;
    state_.rightDirectionReady = rightReady;
    state_.leftDriveCommand = leftReady ? leftCommand : 0.0f;
    state_.rightDriveCommand = rightReady ? rightCommand : 0.0f;
    state_.enabled = enabled;

    if (begun_) {
        writeRelay(leftPin_, state_.leftReverse, leftActiveLow_);
        writeRelay(rightPin_, state_.rightReverse, rightActiveLow_);
        writeRelay(brushPin_, state_.brushReverse, brushActiveLow_);
    }
}

RelayOutputState RelayController::update(float leftTarget, float rightTarget,
                                         float leftCurrent, float rightCurrent,
                                         bool brushReverseRequest,
                                         bool inputsValid, bool controlPermitted,
                                         uint32_t nowMs) {
    if (!begun_ || !outputsEnabled_ || !inputsValid || !controlPermitted) {
        forceInactive();
        return state_;
    }

    const bool leftReady = updateTrack(leftTrack_, leftTarget, leftCurrent, nowMs);
    const bool rightReady = updateTrack(rightTrack_, rightTarget, rightCurrent, nowMs);

    // BrushController changes this flag only after its stop dwell. The brush
    // relay is therefore changed after its own controlled stop sequence.
    brushReverse_ = brushReverseRequest;
    publishState(leftReady, rightReady, leftCurrent, rightCurrent, true);
    return state_;
}

void RelayController::forceInactive() {
    leftTrack_.reverse = false;
    leftTrack_.switching = false;
    rightTrack_.reverse = false;
    rightTrack_.switching = false;
    brushReverse_ = false;

    state_.leftReverse = false;
    state_.rightReverse = false;
    state_.brushReverse = false;
    state_.leftDirectionReady = false;
    state_.rightDirectionReady = false;
    state_.leftDriveCommand = 0.0f;
    state_.rightDriveCommand = 0.0f;
    state_.enabled = false;

    if (begun_) {
        writeRelay(leftPin_, false, leftActiveLow_);
        writeRelay(rightPin_, false, rightActiveLow_);
        writeRelay(brushPin_, false, brushActiveLow_);
    }
}

RelayOutputState RelayController::getState() const {
    return state_;
}
