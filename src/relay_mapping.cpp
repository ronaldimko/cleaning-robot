#include "relay_mapping.h"

#include <math.h>

RelayRequests mapRelayRequests(float ch1, float ch2,
                                bool ch3Reverse, bool ch4Reverse,
                                bool inputsValid, bool controlPermitted,
                                bool ch4Allowed, float threshold) {
    RelayRequests result;

    if (!inputsValid || !controlPermitted ||
        !isfinite(ch1) || !isfinite(ch2) ||
        ch1 < -1.0f || ch1 > 1.0f ||
        ch2 < -1.0f || ch2 > 1.0f ||
        !isfinite(threshold) || threshold < 0.0f || threshold >= 1.0f) {
        return result;
    }

    result.permitted = true;
    // Negative calibrated command selects the reverse/alternate state.
    // Near-neutral returns the associated relay to its inactive/default state.
    result.ch1Reverse = ch1 < -threshold;
    result.ch2Reverse = ch2 < -threshold;
    result.ch3Reverse = ch3Reverse;
    result.ch4Allowed = ch4Allowed;
    result.ch4Reverse = ch4Allowed && ch4Reverse;
    return result;
}
