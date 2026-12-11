#include "relay_mapping.h"

#include <math.h>

RelayRequests mapRelayRequests(float ch1, float ch2,
                               bool ch3Reverse, bool ch4Reverse,
                               bool inputsValid, bool controlPermitted,
                               bool ch4HardwareReady, float threshold) {
    RelayRequests result;

    // При любой ошибке оставляем значения по умолчанию: все реле OFF.
    if (!inputsValid || !controlPermitted ||
        !isfinite(ch1) || !isfinite(ch2) ||
        ch1 < -1.0f || ch1 > 1.0f ||
        ch2 < -1.0f || ch2 > 1.0f ||
        !isfinite(threshold) || threshold < 0.0f || threshold >= 1.0f) {
        return result;
    }

    result.permitted = true;

    // Отрицательный сигнал выбирает альтернативное направление.
    // Нейтраль и положительный сигнал оставляют реле в состоянии OFF.
    result.ch1Reverse = ch1 < -threshold;
    result.ch2Reverse = ch2 < -threshold;

    // Эти два направления уже обработаны специализированными автоматами.
    result.ch3Reverse = ch3Reverse;
    result.ch4Reverse = ch4HardwareReady && ch4Reverse;
    return result;
}
