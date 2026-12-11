#pragma once

#include <stdint.h>

class TrackRelayLogic {
public:
    bool update(float targetCommand, float currentCommand, uint32_t nowMs,
                uint32_t dwellMs, float zeroThreshold);
    void reset();

    bool isReverse() const;
    bool isSwitching() const;

private:
    bool reverse_ = false;
    bool switching_ = false;
    bool pendingReverse_ = false;
    uint32_t switchStartedMs_ = 0;
};
