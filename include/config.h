#pragma once
#include <Arduino.h>

namespace Config {
constexpr uint32_t SERIAL_BAUD = 115200;
// Частота вывода диагностической телеметрии в Serial Monitor: 1 раз в секунду.
constexpr uint32_t SERIAL_TELEMETRY_INTERVAL_MS = 1000;
// Частота обновления трёх физических MCP4725 от радиоуправления.
constexpr uint32_t DAC_UPDATE_INTERVAL_MS = 20;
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
// Подтверждение устойчивой нейтрали при старте и после потери сигнала.
constexpr uint32_t RADIO_ARM_NEUTRAL_HOLD_MS = 250;

// Предварительная скорость изменения нормализованной команды гусениц.
// Значение подлежит настройке после испытаний с конкретными контроллерами.
// Ускоренное изменение команды гусениц: от полного хода до нуля примерно 250 мс.
constexpr float DRIVE_SLEW_PER_SECOND = 4.0f;

// Стендовая конфигурация: используются только три релейных выхода SSR1–SSR3
// на GPIO16/17/13. SSR4/GPIO23 исключён из логики.
constexpr bool BENCH_TEST_MODE = true;
// По первому стендовому наблюдению входы платы активны по LOW.
// Подтвердить по индикаторам каждого канала; при несовпадении изменить отдельно.
constexpr bool RELAY_CH1_ACTIVE_LOW = true;
constexpr bool RELAY_CH2_ACTIVE_LOW = true;
constexpr bool RELAY_CH3_ACTIVE_LOW = true;
// Порог реверса гусениц согласован с программным порогом их DAC,
 // чтобы небольшие колебания около нейтрали не переключали SSR.
constexpr float RELAY_CHANNEL_REVERSE_THRESHOLD = 0.08f;
constexpr bool RELAY_GPIO_OUTPUTS_ENABLED = true;

// Параметры программного управления щёткой.
// Перед реверсом используется короткая выдержка после расчётного снижения команды до нуля.
// Значения нужно подтвердить на стенде по фактическому выбегу щётки.
constexpr float BRUSH_SLEW_PER_SECOND = 0.8f;
constexpr uint32_t BRUSH_REVERSE_STOP_DWELL_MS = 250;
constexpr uint32_t BRUSH_REVERSE_CONTACT_SETTLE_MS = 250;
constexpr float BRUSH_ACTIVATION_THRESHOLD = 0.01f;

// Параметры программного управления линейным актуатором BTS7960.
// Предварительные значения для стендовой отладки, не параметры силовой части.
constexpr float ACTUATOR_SLEW_PER_SECOND = 1.0f;
constexpr uint32_t ACTUATOR_DIRECTION_DEADTIME_MS = 150;
constexpr float ACTUATOR_ACTIVATION_THRESHOLD = 0.01f;
// Штатное управление остаётся выключено до полноценной интеграции концевиков.
constexpr bool ACTUATOR_LIMITS_CONFIGURED = false;
constexpr bool ACTUATOR_OUTPUTS_ENABLED = false;

// Отдельный наладочный режим: разрешается только явной командой Serial,
// после нейтрали всех каналов, с ограниченной скважностью и коротким jog.
constexpr bool ACTUATOR_COMMISSIONING_MODE = true;
constexpr uint8_t ACTUATOR_COMMISSIONING_MAX_PWM = 64; // 25% от диапазона 8 бит.
constexpr uint32_t ACTUATOR_COMMISSIONING_NEUTRAL_HOLD_MS = 250;
constexpr uint32_t ACTUATOR_COMMISSIONING_ARM_TIMEOUT_MS = 10000;
constexpr uint32_t ACTUATOR_COMMISSIONING_MAX_JOG_MS = 1200;
}
