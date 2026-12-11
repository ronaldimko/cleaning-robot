#include "relay_logic.h"

#include <math.h>

bool TrackRelayLogic::update(float targetCommand, float currentCommand,
                             uint32_t nowMs, uint32_t dwellMs,
                             float zeroThreshold) {
    if (!isfinite(targetCommand) || !isfinite(currentCommand) ||
        targetCommand < -1.0f || targetCommand > 1.0f ||
        currentCommand < -1.0f || currentCommand > 1.0f ||
        !isfinite(zeroThreshold) || zeroThreshold < 0.0f ||
        zeroThreshold >= 1.0f) {
        switching_ = false;
        return false;
    }

    const bool targetNeutral = fabsf(targetCommand) <= zeroThreshold;
    const bool requestedReverse = targetCommand < -zeroThreshold;
    const bool currentMatchesRelay =
        reverse_ ? currentCommand <= zeroThreshold
                 : currentCommand >= -zeroThreshold;

    if (targetNeutral || requestedReverse == reverse_) {
        switching_ = false;
        // Do not pass a signed speed command to the wrong relay direction.
        return currentMatchesRelay;
    }

    if (!switching_) {
        if (fabsf(currentCommand) > zeroThreshold) {
            return false;
        }
        switching_ = true;
        pendingReverse_ = requestedReverse;
        switchStartedMs_ = nowMs;
        return false;
    }

    if (requestedReverse != pendingReverse_) {
        switching_ = false;
        return currentMatchesRelay;
    }

    if (nowMs - switchStartedMs_ < dwellMs) {
        return false;
    }

    reverse_ = pendingReverse_;
    switching_ = false;
    return true;
}

void TrackRelayLogic::reset() {
    reverse_ = false;
    switching_ = false;
    pendingReverse_ = false;
    switchStartedMs_ = 0;
}

bool TrackRelayLogic::isReverse() const {
    return reverse_;
}

bool TrackRelayLogic::isSwitching() const {
    return switching_;
}
