#pragma once
#include <Arduino.h>

// Распиновка по ТЗ, редакция 1.1. Сверить с конкретной платой.
namespace Pins {
constexpr uint8_t RADIO_CH1_STEERING = 34;
constexpr uint8_t RADIO_CH2_THROTTLE = 35;
constexpr uint8_t RADIO_CH3_BRUSH = 32;
constexpr uint8_t RADIO_CH4_ACTUATOR = 33;
constexpr uint8_t I2C0_SDA = 21;
constexpr uint8_t I2C0_SCL = 22;
constexpr uint8_t I2C1_SDA = 18;
constexpr uint8_t I2C1_SCL = 19;
constexpr uint8_t RELAY_CH1 = 16; // SSR1 — RC channel CH1
constexpr uint8_t RELAY_CH2 = 17; // SSR2 — RC channel CH2
constexpr uint8_t RELAY_CH3 = 13; // SSR3 — RC channel CH3
constexpr uint8_t RELAY_CH4 = 23; // SSR4 — RC channel CH4; GPIO23 unused elsewhere.
constexpr uint8_t ACTUATOR_RPWM = 25;
constexpr uint8_t ACTUATOR_LPWM = 26;
constexpr uint8_t ACTUATOR_ENABLE = 27; // R_EN/L_EN совместно по ТЗ; проверить плату BTS7960.
}
