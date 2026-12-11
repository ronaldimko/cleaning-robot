#include "relay_control.h"

#include <Arduino.h>

RelayController::RelayController(uint8_t ch1Pin, uint8_t ch2Pin,
                                 uint8_t ch3Pin, uint8_t ch4Pin,
                                 bool ch1ActiveLow, bool ch2ActiveLow,
                                 bool ch3ActiveLow, bool ch4ActiveLow,
                                 bool outputsEnabled)
    : pins_{ch1Pin, ch2Pin, ch3Pin, ch4Pin},
      activeLow_{ch1ActiveLow, ch2ActiveLow, ch3ActiveLow, ch4ActiveLow},
      outputsEnabled_(outputsEnabled) {}

void RelayController::writeRelay(uint8_t index, bool active) {
    if (index >= RELAY_COUNT) {
        return;
    }

    const bool outputActive = outputsEnabled_ && active;
    const uint8_t inactiveLevel = activeLow_[index] ? HIGH : LOW;
    const uint8_t activeLevel = activeLow_[index] ? LOW : HIGH;

    digitalWrite(pins_[index], outputActive ? activeLevel : inactiveLevel);
}

void RelayController::begin() {
    if (begun_) {
        return;
    }

    // Сначала выставить уровень OFF в выходном регистре, затем включить OUTPUT.
    // Аппаратные подтяжки всё равно нужны на время reset/boot ESP32.
    for (uint8_t i = 0; i < RELAY_COUNT; ++i) {
        digitalWrite(pins_[i], activeLow_[i] ? HIGH : LOW);
    }

    for (uint8_t i = 0; i < RELAY_COUNT; ++i) {
        pinMode(pins_[i], OUTPUT);
    }

    begun_ = true;
    forceInactive();
}

RelayOutputState RelayController::update(const RelayRequests& requests) {
    // Не принимать команды до инициализации, при общей блокировке
    // или если физические релейные выходы отключены в конфигурации.
    if (!begun_ || !outputsEnabled_ || !requests.permitted) {
        forceInactive();
        return state_;
    }

    state_.ch1Reverse = requests.ch1Reverse;
    state_.ch2Reverse = requests.ch2Reverse;
    state_.ch3Reverse = requests.ch3Reverse;
    state_.ch4Reverse = requests.ch4Reverse;
    state_.enabled = true;

    writeRelay(0, state_.ch1Reverse);
    writeRelay(1, state_.ch2Reverse);
    writeRelay(2, state_.ch3Reverse);
    writeRelay(3, state_.ch4Reverse);

    return state_;
}

void RelayController::forceInactive() {
    state_.ch1Reverse = false;
    state_.ch2Reverse = false;
    state_.ch3Reverse = false;
    state_.ch4Reverse = false;
    state_.enabled = false;

    if (!begun_) {
        return;
    }

    for (uint8_t i = 0; i < RELAY_COUNT; ++i) {
        writeRelay(i, false);
    }
}

RelayOutputState RelayController::getState() const {
    return state_;
}
