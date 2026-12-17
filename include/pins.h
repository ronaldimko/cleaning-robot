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

// Дополнительные каналы MC8RE-V2: CH7 доступен как PWM, CH8 — только через SBUS.

constexpr uint8_t RADIO_CH7_SERVO = 36;       // GPIO36, только вход.
constexpr uint8_t RADIO_SBUS_RX = 39;   // GPIO39/VN: UART2 RX для SBUS.

// Дополнительные исполнительные выходы.
constexpr uint8_t SERVO_OUTPUT = 4;    // PWM-сигнал сервопривода.
constexpr uint8_t SERVICE_WIFI_JUMPER = 14; // Перемычка GPIO14-GND включает сервисный Wi-Fi при старте.

constexpr uint8_t RELAY_CH1 = 16; // SSR1 — реверс левой гусеницы.
constexpr uint8_t RELAY_CH2 = 17; // SSR2 — реверс правой гусеницы.
constexpr uint8_t RELAY_CH3 = 13; // SSR3 — реверс щётки.


// Встроенные 8-битные ЦАП ESP32 задают скорость гусениц.
constexpr uint8_t TRACK_LEFT_DAC = 25;
constexpr uint8_t TRACK_RIGHT_DAC = 26;

// Щётка получает цифровую команду включения/выключения.
constexpr uint8_t BRUSH_ENABLE = 18;

// PWM актуатора использует GPIO21/22. R_EN/L_EN подключены напрямую к 3,3 В.
constexpr uint8_t ACTUATOR_RPWM = 21;
constexpr uint8_t ACTUATOR_LPWM = 22;
}

