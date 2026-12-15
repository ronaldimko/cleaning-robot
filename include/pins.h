#pragma once
#include <Arduino.h>

// Распиновка по ТЗ. Все номера GPIO относятся к ESP32.
namespace Pins {
// Программная перестановка радиоканалов:
// логический CH1 считывается с GPIO35 (физический выход приёмника CH2),
// логический CH2 считывается с GPIO34 (физический выход приёмника CH1).
constexpr uint8_t RADIO_CH1_STEERING = 35;
constexpr uint8_t RADIO_CH2_THROTTLE = 34;
constexpr uint8_t RADIO_CH3_BRUSH = 32;
constexpr uint8_t RADIO_CH4_ACTUATOR = 33;

// Дополнительные каналы радиоприёмника:
// CH7 управляет сервоприводом, CH8 ограничивает скорость гусениц.
constexpr uint8_t RADIO_CH7_SERVO = 36;       // GPIO36, только вход.
constexpr uint8_t RADIO_CH8_SPEED_LIMIT = 39; // GPIO39, только вход.

// Дополнительные исполнительные выходы.
constexpr uint8_t MCP_POWER_RELAY = 2; // Реле, канал 4: питание модулей MCP4725.
constexpr uint8_t SERVO_OUTPUT = 4;    // PWM-сигнал сервопривода.
constexpr uint8_t SERVICE_WIFI_JUMPER = 14; // Перемычка GPIO14-GND включает сервисный Wi-Fi при старте.

constexpr uint8_t I2C0_SDA = 21;
constexpr uint8_t I2C0_SCL = 22;
constexpr uint8_t I2C1_SDA = 18;
constexpr uint8_t I2C1_SCL = 19;

constexpr uint8_t RELAY_CH1 = 16; // SSR1 — реверс левой гусеницы.
constexpr uint8_t RELAY_CH2 = 17; // SSR2 — реверс правой гусеницы.
constexpr uint8_t RELAY_CH3 = 13; // SSR3 — реверс щётки.
constexpr uint8_t GPIO23_UNUSED = 23; // GPIO23 больше не используется для реле питания MCP.

constexpr uint8_t ACTUATOR_RPWM = 25;
constexpr uint8_t ACTUATOR_LPWM = 26;
constexpr uint8_t ACTUATOR_ENABLE = 27; // R_EN/L_EN совместно по ТЗ; проверить плату BTS7960.
}
