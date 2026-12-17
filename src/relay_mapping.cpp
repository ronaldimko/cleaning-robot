#include "relay_mapping.h"

#include <math.h>

bool relayControlPermit(bool radioArmed, bool directOutputsReady,
                        bool benchTestMode) {
    // Стендовый режим обходит только проверку готовности выходов, но не радиоблокировку.
    return radioArmed && (benchTestMode || directOutputsReady);
}

RelayRequests mapRelayRequests(float leftTrack, float rightTrack,
                               bool ch3Reverse,
                               bool inputsValid, bool controlPermitted,
                               float threshold) {
    RelayRequests result;

    // При любой ошибке оставить все три релейных выхода выключенными.
    if (!inputsValid || !controlPermitted ||
        !isfinite(leftTrack) || !isfinite(rightTrack) ||
        leftTrack < -1.0f || leftTrack > 1.0f ||
        rightTrack < -1.0f || rightTrack > 1.0f ||
        !isfinite(threshold) || threshold < 0.0f || threshold >= 1.0f) {
        return result;
    }

    result.permitted = true;

    // Реле включается только для той гусеницы, которой нужна обратная тяга.
    // При развороте на месте одна команда обычно положительная, другая отрицательная.
    result.ch1Reverse = leftTrack < -threshold;
    result.ch2Reverse = rightTrack < -threshold;
    result.ch3Reverse = ch3Reverse;
    return result;
}

