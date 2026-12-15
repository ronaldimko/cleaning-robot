#pragma once

#include <Arduino.h>

struct RadioChannelReading {
    uint16_t pulseUs = 0;
    uint32_t ageMs = 0;
    bool valid = false;
};

struct RadioSnapshot {
    RadioChannelReading ch1;
    RadioChannelReading ch2;
    RadioChannelReading ch3;
    RadioChannelReading ch4;
    RadioChannelReading ch7;
    RadioChannelReading ch8;
    // Все используемые каналы должны иметь свежий корректный PWM.
    bool allChannelsValid = false;
};

class RadioInput {
public:
    // Инициализирует входы CH1-CH4, CH7 и CH8 и прерывания CHANGE.
    void begin();

    // valid означает только свежий корректный PWM-импульс,
    // но НЕ подтверждает наличие радиосвязи (RF link).
    RadioSnapshot read() const;

private:
    bool begun_ = false;
};
