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
constexpr uint8_t RELAY_LEFT_REVERSE = 16;
constexpr uint8_t RELAY_RIGHT_REVERSE = 17;
constexpr uint8_t RELAY_BRUSH_REVERSE = 13;
constexpr uint8_t RELAY_ACTUATOR_REVERSE = 23; // SSR4 / CH4; GPIO23 is unused elsewhere in this project.
constexpr uint8_t ACTUATOR_RPWM = 25;
constexpr uint8_t ACTUATOR_LPWM = 26;
constexpr uint8_t ACTUATOR_ENABLE = 27; // R_EN/L_EN совместно по ТЗ; проверить плату BTS7960.
}
