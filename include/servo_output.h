#pragma once

#include <stdint.h>
#include "radio_input.h"

class ServoOutput {
public:
    // Инициализировать PWM-сигнал 50 Гц и установить серво в нейтраль.
    bool begin();

    // При валидном CH7 преобразовать входной импульс в команду 1000–2000 мкс.
    // При потере радиосвязи удерживать последнюю безопасную позицию, не центрировать
    // сервопривод рывком и не следовать за PWM FailSafe/удержанным значением приёмника.
    void update(const RadioChannelReading& channel, bool controlPermitted);

    void center();
    bool isReady() const;
    uint16_t currentPulseUs() const;

private:
    bool ready_ = false;
    uint16_t currentPulseUs_ = 0;
    uint16_t lastAcceptedInputPulseUs_ = 0;

    void writePulseUs(uint16_t pulseUs);
};
