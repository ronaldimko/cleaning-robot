#pragma once
#include <Arduino.h>

namespace Config {
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t DAC_LEFT_ADDRESS = 0x60;
constexpr uint8_t DAC_RIGHT_ADDRESS = 0x61;
constexpr uint8_t DAC_BRUSH_ADDRESS = 0x60;

// MC8RE-V2 PWM: nominal 1000-2000 us; with trim/mixing may be 880-2120 us.
// These are broad plausibility bounds, not joystick calibration endpoints.
constexpr uint16_t RADIO_MIN_VALID_PULSE_US = 800;
constexpr uint16_t RADIO_MAX_VALID_PULSE_US = 2200;
constexpr uint32_t RADIO_SIGNAL_TIMEOUT_MS = 100; // Approximately 7 receiver frames at 14 ms.
constexpr uint32_t RADIO_CENTER_CAPTURE_MS = 2000;
constexpr uint16_t RADIO_CENTER_MAX_JITTER_US = 80;
constexpr float RADIO_DEFAULT_DEADBAND = 0.04f;

// Общая программная блокировка всех команд до устойчивой нейтрали CH1-CH4.
// Не заменяет аппаратный аварийный останов и RF FailSafe по SBUS.
constexpr float RADIO_ARM_NEUTRAL_THRESHOLD = 0.08f;
constexpr uint32_t RADIO_ARM_NEUTRAL_HOLD_MS = 1500;

// Предварительная скорость изменения нормализованной команды гусениц.
// Значение подлежит настройке после испытаний с конкретными контроллерами.
constexpr float DRIVE_SLEW_PER_SECOND = 0.8f;

// Релейные выходы реверса. По умолчанию SSR срабатывает от HIGH (3,3 В).
// Если вход конкретного модуля активен LOW, изменить соответствующий флаг.
// Электрическую совместимость входа SSR с 3,3 В проверить по маркировке/паспорту.
constexpr bool RELAY_CH1_ACTIVE_LOW = false;
constexpr bool RELAY_CH2_ACTIVE_LOW = false;
constexpr bool RELAY_CH3_ACTIVE_LOW = false;
constexpr bool RELAY_CH4_ACTIVE_LOW = false;
constexpr float RELAY_CHANNEL_REVERSE_THRESHOLD = 0.01f;
constexpr bool RELAY_GPIO_OUTPUTS_ENABLED = true;
constexpr uint32_t TRACK_RELAY_DIRECTION_DWELL_MS = 300;
constexpr float TRACK_RELAY_ZERO_THRESHOLD = 0.01f;

// Параметры программного управления щёткой.
// Времена реверса предварительные, не заменяют подтверждение остановки двигателя.
constexpr float BRUSH_SLEW_PER_SECOND = 0.8f;
constexpr uint32_t BRUSH_REVERSE_STOP_DWELL_MS = 1000;
constexpr uint32_t BRUSH_REVERSE_CONTACT_SETTLE_MS = 250;
constexpr float BRUSH_ACTIVATION_THRESHOLD = 0.01f;

// Параметры программного управления линейным актуатором BTS7960.
// Предварительные значения для стендовой отладки, не параметры силовой части.
constexpr float ACTUATOR_SLEW_PER_SECOND = 1.0f;
constexpr uint32_t ACTUATOR_DIRECTION_DEADTIME_MS = 150;
constexpr float ACTUATOR_ACTIVATION_THRESHOLD = 0.01f;
// До назначения GPIO, подключения и проверки обоих концевиков оставить false.
constexpr bool ACTUATOR_LIMITS_CONFIGURED = false;

// Power-stage outputs intentionally remain disabled until hardware interfaces are confirmed.
constexpr bool DRIVE_OUTPUTS_ENABLED = false;
constexpr bool ACTUATOR_OUTPUTS_ENABLED = false;
}
