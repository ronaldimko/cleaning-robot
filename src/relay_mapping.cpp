#include "relay_mapping.h"

#include <math.h>

RelayRequests mapRelayRequests(float ch1, float ch2,
                               bool ch3Reverse,
                               bool inputsValid, bool controlPermitted,
                               float threshold) {
    RelayRequests result;

    // При любой ошибке оставить все три релейных выхода выключенными.
    if (!inputsValid || !controlPermitted ||
        !isfinite(ch1) || !isfinite(ch2) ||
        ch1 < -1.0f || ch1 > 1.0f ||
        ch2 < -1.0f || ch2 > 1.0f ||
        !isfinite(threshold) || threshold < 0.0f || threshold >= 1.0f) {
        return result;
    }

    result.permitted = true;
    result.ch1Reverse = ch1 < -threshold;
    result.ch2Reverse = ch2 < -threshold;
    result.ch3Reverse = ch3Reverse;
    return result;
}
