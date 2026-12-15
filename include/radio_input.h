#pragma once

#include <stdint.h>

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
    // MIN/CENTER/MAX калибруются только для CH1–CH4.
    // CH7 и CH8 только измеряются; калибровка им не нужна.
    bool calibrationInputsValid() const {
        return ch1.valid && ch2.valid && ch3.valid && ch4.valid;
    }

    // Общее разрешение управления по-прежнему требует все шесть каналов.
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
