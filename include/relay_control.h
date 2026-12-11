#pragma once

#include <stdint.h>
#include "relay_mapping.h"

struct RelayOutputState {
    bool ch1Reverse;
    bool ch2Reverse;
    bool ch3Reverse;
    bool ch4Reverse;
    bool enabled;

    RelayOutputState()
        : ch1Reverse(false), ch2Reverse(false), ch3Reverse(false),
          ch4Reverse(false), enabled(false) {}
};

class RelayController {
public:
    RelayController(uint8_t ch1Pin, uint8_t ch2Pin,
                    uint8_t ch3Pin, uint8_t ch4Pin,
                    bool ch1ActiveLow, bool ch2ActiveLow,
                    bool ch3ActiveLow, bool ch4ActiveLow,
                    bool outputsEnabled);

    void begin();
    RelayOutputState update(const RelayRequests& requests);
    RelayOutputState getState() const;
    void forceInactive();

private:
    uint8_t pins_[4];
    bool activeLow_[4];
    bool outputsEnabled_;
    bool begun_ = false;
    RelayOutputState state_;

    void writeRelay(uint8_t index, bool active);
};
