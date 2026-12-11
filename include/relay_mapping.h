#pragma once

#include <stdint.h>

struct RelayRequests {
    bool permitted;
    bool ch1Reverse;
    bool ch2Reverse;
    bool ch3Reverse;
    bool ch4Reverse;

    RelayRequests()
        : permitted(false), ch1Reverse(false), ch2Reverse(false),
          ch3Reverse(false), ch4Reverse(false) {}
};

// CH1/CH2 use the sign of their calibrated input.
// CH3/CH4 use direction decisions from their dedicated controllers.
// CH4 is additionally gated by the actuator hardware-safety configuration.
RelayRequests mapRelayRequests(float ch1, float ch2,
                                bool ch3Reverse, bool ch4Reverse,
                                bool inputsValid, bool controlPermitted,
                                bool ch4Allowed, float threshold);
