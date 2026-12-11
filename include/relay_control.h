#pragma once

#include <stdint.h>
#include "relay_mapping.h"

struct RelayOutputState {
    bool ch1Reverse;
    bool ch2Reverse;
    bool ch3Reverse;
    bool outputsPermitted;

    RelayOutputState()
        : ch1Reverse(false),
          ch2Reverse(false),
          ch3Reverse(false),
          outputsPermitted(false) {}
};

class RelayController {
public:
    RelayController(uint8_t ch1Pin, uint8_t ch2Pin, uint8_t ch3Pin,
                    bool ch1ActiveLow, bool ch2ActiveLow,
                    bool ch3ActiveLow, bool outputsEnabled);

    // Установить безопасные уровни до перевода GPIO в OUTPUT.
    void begin();

    // Применить сформированные и уже проверенные логические запросы.
    RelayOutputState update(const RelayRequests& requests);

    void forceInactive();

private:
    static constexpr uint8_t RELAY_COUNT = 3;

    // Индексы 0..2 соответствуют SSR1..SSR3 / CH1..CH3.
    uint8_t pins_[RELAY_COUNT];
    bool activeLow_[RELAY_COUNT];
    bool outputsEnabled_;
    bool begun_ = false;
    RelayOutputState state_;

    void writeRelay(uint8_t index, bool active);
};
