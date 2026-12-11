#pragma once

#include <stdint.h>

// Логические запросы для четырёх физических SSR.
// permitted=false означает, что все четыре выхода должны быть выключены.
struct RelayRequests {
    bool permitted;
    bool ch1Reverse;
    bool ch2Reverse;
    bool ch3Reverse;
    bool ch4Reverse;

    RelayRequests()
        : permitted(false),
          ch1Reverse(false),
          ch2Reverse(false),
          ch3Reverse(false),
          ch4Reverse(false) {}
};

// SSR1/SSR2 получают запрос направления по знаку CH1/CH2.
// SSR3 получает реверс от BrushController после выдержки останова.
// SSR4 получает выбранное направление ActuatorController и отдельное
// разрешение, которое нельзя включать без проверенных концевиков/драйвера.
RelayRequests mapRelayRequests(float ch1, float ch2,
                               bool ch3Reverse, bool ch4Reverse,
                               bool inputsValid, bool controlPermitted,
                               bool ch4HardwareReady, float threshold);
