#pragma once

#include <stdint.h>

// Логические запросы только для используемых реле SSR1–SSR3.
struct RelayRequests {
    bool permitted;
    bool ch1Reverse;
    bool ch2Reverse;
    bool ch3Reverse;

    RelayRequests()
        : permitted(false),
          ch1Reverse(false),
          ch2Reverse(false),
          ch3Reverse(false) {}
};

// SSR1/SSR2 получают направление по знаку уже смешанных команд левой/правой гусеницы.
// SSR3 получает реверс от BrushController после выдержки останова.
// SSR4 полностью исключён из управляющей логики.
RelayRequests mapRelayRequests(float leftTrack, float rightTrack,
                               bool ch3Reverse,
                               bool inputsValid, bool controlPermitted,
                               float threshold);

// Разрешение релейных выходов:
// - радиоблокировка обязательна всегда;
// - в BENCH_TEST_MODE допускается отдельная проверка SSR без подключённых DAC;
// - в рабочем режиме дополнительно требуется исправная запись всех DAC.
bool relayControlPermit(bool radioArmed, bool dacOutputsHealthy,
                        bool benchTestMode);
