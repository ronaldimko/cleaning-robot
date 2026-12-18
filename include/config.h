#pragma once
#include <Arduino.h>

namespace Config {
// Параметры локальной сервисной Wi-Fi-точки доступа.
constexpr char WEB_AP_SSID[] = "Crawler-Setup";
constexpr uint8_t WEB_AP_CHANNEL = 6;
constexpr uint8_t WEB_AP_MAX_CLIENTS = 2;
constexpr uint16_t WEB_HTTP_PORT = 80;
constexpr char WEB_UI_VERSION[] = "1.10.0";
// Основной цикл публикует веб-телеметрию не чаще 1 раза в секунду
// и только пока подключён хотя бы один клиент веб-панели.
constexpr uint32_t WEB_TELEMETRY_PUBLISH_INTERVAL_MS = 1000;
// Игнорировать колебания входного PWM сервопривода до 8 мкс.
constexpr uint16_t SERVO_INPUT_DEADBAND_US = 8;

constexpr uint32_t SERIAL_BAUD = 115200;
// Частота вывода диагностической телеметрии в Serial Monitor: 1 раз в секунду.
constexpr uint32_t SERIAL_TELEMETRY_INTERVAL_MS = 1000;
// Частота обновления выходов скорости гусениц и включения щётки.
constexpr uint32_t OUTPUT_UPDATE_INTERVAL_MS = 20;

/* Дополнительные входы и выходы радиоуправления. */

// Серво: вход CH7 1000–2000 мкс преобразуется в безопасный стандартный
// выходной диапазон 1000–2000 мкс. Не растягивать PWM до механических упоров.
constexpr uint32_t SERVO_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_PWM_RESOLUTION_BITS = 16;
constexpr uint8_t SERVO_LEDC_CHANNEL = 4; // CH4/CH5 LEDC свободен; BTS7960 занимает CH6/CH7.
constexpr uint16_t SERVO_MIN_PULSE_US = 1000;
constexpr uint16_t SERVO_NEUTRAL_PULSE_US = 1500;
constexpr uint16_t SERVO_MAX_PULSE_US = 2000;

// CH8 из SBUS: raw 200..1800 преобразуется в эквивалент 1000..2000 мкс.
// Регулятор CH8 задаёт верхний предел встроенных DAC гусениц.
constexpr uint16_t RADIO_SPEED_LIMIT_MIN_US = 1000;
constexpr uint16_t RADIO_SPEED_LIMIT_MAX_US = 2000;
// Встроенные DAC ESP32 выдают выходное напряжение до 3,3 В.
constexpr float ESP32_DAC_MAX_VOLTAGE = 3.3f;
constexpr float TRACK_DAC_MAX_VOLTAGE_MIN = 2.5f;
constexpr float TRACK_DAC_MAX_VOLTAGE_MAX = ESP32_DAC_MAX_VOLTAGE;

// MC8RE-V2 PWM: nominal 1000-2000 us; with trim/mixing may be 880-2120 us.
// These are broad plausibility bounds, not joystick calibration endpoints.
constexpr uint16_t RADIO_MIN_VALID_PULSE_US = 800;
constexpr uint16_t RADIO_MAX_VALID_PULSE_US = 2200;
constexpr uint32_t RADIO_SIGNAL_TIMEOUT_MS = 100; // Approximately 7 receiver frames at 14 ms.
constexpr uint32_t RADIO_CENTER_CAPTURE_MS = 2000;
constexpr uint16_t RADIO_CENTER_MAX_JITTER_US = 80;
constexpr float RADIO_DEFAULT_DEADBAND = 0.04f;
// CH3 — трёхпозиционный тумблер щётки: крайние положения задают +/-,
// среднее положение и его допуск должны давать строго нулевую команду.
// Нейтральная полоса = +/-25% каждой половины откалиброванного диапазона.
constexpr float RADIO_CH3_ZERO_DEADBAND = 0.25f;

// Общая программная блокировка всех команд до устойчивой нейтрали CH1-CH4.
// Не заменяет аппаратный аварийный останов и RF FailSafe по SBUS.
constexpr float RADIO_ARM_NEUTRAL_THRESHOLD = 0.08f;
// Подтверждение устойчивой нейтрали при старте и после потери сигнала.
constexpr uint32_t RADIO_ARM_NEUTRAL_HOLD_MS = 250;

// Предварительная скорость изменения нормализованной команды гусениц.
// Значение подлежит настройке после испытаний с конкретными контроллерами.
// Ускоренное изменение команды гусениц: от полного хода до нуля примерно 250 мс.
constexpr float DRIVE_SLEW_PER_SECOND = 4.0f;

// SSR1–SSR3 на GPIO16/17/13 управляют реверсом приводов.

constexpr bool BENCH_TEST_MODE = true;
// По первому стендовому наблюдению входы платы активны по LOW.
// Подтвердить по индикаторам каждого канала; при несовпадении изменить отдельно.
constexpr bool RELAY_CH1_ACTIVE_LOW = true;
constexpr bool RELAY_CH2_ACTIVE_LOW = true;
constexpr bool RELAY_CH3_ACTIVE_LOW = true;
// Порог реверса гусениц согласован с порогом их прямых DAC-выходов,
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
constexpr float ACTUATOR_SLEW_PER_SECOND = 4.0f;
constexpr uint32_t ACTUATOR_DIRECTION_DEADTIME_MS = 150;
// CH4 остаётся заблокированным первые 2 секунды после запуска ESP32.
constexpr uint32_t ACTUATOR_STARTUP_DELAY_MS = 2000;
constexpr float ACTUATOR_ACTIVATION_THRESHOLD = 0.01f;
// Штатное управление CH4 через BTS7960 включено.
// Ожидается, что встроенные концевики актуатора исправны и аппаратно отключают
// питание двигателя на обоих крайних положениях. ESP32 внешние концевики не читает.
constexpr bool ACTUATOR_LIMITS_CONFIGURED = true;
constexpr bool ACTUATOR_OUTPUTS_ENABLED = true;
}

