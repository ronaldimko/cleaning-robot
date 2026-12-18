#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <Preferences.h>
#include <esp_log.h>

#include "pins.h"
#include "config.h"
#include "radio_input.h"
#include "radio_calibration.h"
#include "drive_control.h"
#include "brush_control.h"
#include "actuator_control.h"
#include "radio_safety.h"
#include "relay_control.h"
#include "relay_mapping.h"
#include "servo_output.h"
#include "web_server.h"
#include "terminal_output.h"

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

TerminalOutputDisabled terminal;

namespace {
RadioInput radioInput;
ServoOutput servoOutput;
RadioCalibration radioCalibration;
DriveController driveController(Config::DRIVE_SLEW_PER_SECOND);
BrushController brushController(Config::BRUSH_SLEW_PER_SECOND,
                                Config::BRUSH_REVERSE_STOP_DWELL_MS,
                                Config::BRUSH_REVERSE_CONTACT_SETTLE_MS,
                                Config::BRUSH_ACTIVATION_THRESHOLD);
ActuatorController actuatorController(Config::ACTUATOR_SLEW_PER_SECOND,
                                      Config::ACTUATOR_DIRECTION_DEADTIME_MS,
                                      Config::ACTUATOR_ACTIVATION_THRESHOLD);
RadioSafetySupervisor radioSafety(Config::RADIO_ARM_NEUTRAL_THRESHOLD,
                                  Config::RADIO_ARM_NEUTRAL_HOLD_MS);
BrushRadioSafetyGate brushRadioSafety(Config::RADIO_ARM_NEUTRAL_THRESHOLD,
                                      Config::RADIO_ARM_NEUTRAL_HOLD_MS);
RelayController relayController(
    Pins::RELAY_CH1, Pins::RELAY_CH2, Pins::RELAY_CH3,
    Config::RELAY_CH1_ACTIVE_LOW, Config::RELAY_CH2_ACTIVE_LOW,
    Config::RELAY_CH3_ACTIVE_LOW,
    Config::RELAY_GPIO_OUTPUTS_ENABLED);

bool directOutputsReady = false;
uint32_t lastOutputUpdateMs = 0;
uint8_t lastLeftDacCode = 0;
uint8_t lastRightDacCode = 0;
bool lastBrushOutputActive = false;
uint32_t lastDiagnosticMs = 0;
uint32_t lastRangeNoticeMs = 0;
uint32_t lastWebTelemetryMs = 0;
uint32_t lastWebClientCheckMs = 0;
bool webClientConnected = false;
bool calibrationChangesPending = false;
bool webServiceEnabled = false;
uint32_t systemStartupMs = 0;

// Перемычка замыкает GPIO14 на GND. Требуем пять одинаковых чтений,
// чтобы дребезг/плохой контакт не включил точку доступа случайно.
bool readServiceWifiJumperAtStartup() {
    pinMode(Pins::SERVICE_WIFI_JUMPER, INPUT_PULLUP);
    delay(20);

    uint8_t activeSamples = 0;
    constexpr uint8_t SAMPLE_COUNT = 5;
    for (uint8_t sample = 0; sample < SAMPLE_COUNT; ++sample) {
        if (digitalRead(Pins::SERVICE_WIFI_JUMPER) == LOW) {
            ++activeSamples;
        }
        if (sample + 1U < SAMPLE_COUNT) {
            delay(5);
        }
    }

    return activeSamples == SAMPLE_COUNT;
}

// Запоминаем незавершённую калибровку отдельно от профиля radioCal.
// После перезапуска старый профиль не должен автоматически разрешать движение.
bool writePersistentCalibrationLock(bool locked) {
    Preferences preferences;
    if (!preferences.begin("radioSafe", false)) {
        return false;
    }
    const bool success = preferences.putBool("calLock", locked) > 0;
    preferences.end();
    return success;
}

bool readPersistentCalibrationLock(bool& locked) {
    Preferences preferences;
    // Открываем namespace в режиме записи, чтобы безопасно создать его при первом запуске.
    if (!preferences.begin("radioSafe", false)) {
        return false;
    }
    locked = preferences.getBool("calLock", false);
    preferences.end();
    return true;
}

bool markCalibrationChangesPending() {
    calibrationChangesPending = true;
    if (!writePersistentCalibrationLock(true)) {
        terminal.println("ОШИБКА: не удалось сохранить блокировку калибровки в NVS. Операция отменена.");
        return false;
    }
    return true;
}

bool clearCalibrationChangesPending() {
    if (!writePersistentCalibrationLock(false)) {
        calibrationChangesPending = true;
        terminal.println("ОШИБКА: новый профиль записан, но не удалось снять блокировку NVS. Повторите сохранение.");
        return false;
    }
    calibrationChangesPending = false;
    return true;
}

// BTS7960: PWM перенесён на GPIO21/22; R_EN и L_EN подключены к 3,3 В.
// 20 кГц укладываются в паспортную возможность BTS7960 (до 25 кГц).
constexpr uint32_t BTS7960_PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t BTS7960_PWM_RESOLUTION_BITS = 8;
constexpr uint8_t BTS7960_RPWM_CHANNEL = 6;
constexpr uint8_t BTS7960_LPWM_CHANNEL = 7;
constexpr uint8_t BTS7960_IO_TEST_DUTY = 64;
constexpr uint32_t BTS7960_IO_TEST_STEP_MS = 700;
bool btsPwmReady = false;
bool btsIoTestActive = false;
uint8_t btsIoTestStage = 0;
uint32_t btsIoTestStageStartedMs = 0;

char commandBuffer[96];
size_t commandLength = 0;

void releasePowerStagePins() {
    // До настройки PWM удерживаем оба входа направления в нуле.
    // Внешние подтяжки к GND нужны на время reset/boot ESP32.
    digitalWrite(Pins::ACTUATOR_RPWM, LOW);
    pinMode(Pins::ACTUATOR_RPWM, OUTPUT);
    digitalWrite(Pins::ACTUATOR_LPWM, LOW);
    pinMode(Pins::ACTUATOR_LPWM, OUTPUT);
}

// Совместимая инициализация LEDC для Arduino-ESP32 2.x и 3.x.
bool beginBts7960Pwm() {
    // R_EN/L_EN драйвера аппаратно подключены к 3,3 В.
    digitalWrite(Pins::ACTUATOR_RPWM, LOW);
    digitalWrite(Pins::ACTUATOR_LPWM, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    const bool rpwmOk = ledcAttach(Pins::ACTUATOR_RPWM,
                                   BTS7960_PWM_FREQUENCY_HZ,
                                   BTS7960_PWM_RESOLUTION_BITS);
    const bool lpwmOk = ledcAttach(Pins::ACTUATOR_LPWM,
                                   BTS7960_PWM_FREQUENCY_HZ,
                                   BTS7960_PWM_RESOLUTION_BITS);
    btsPwmReady = rpwmOk && lpwmOk;
    if (rpwmOk) ledcWrite(Pins::ACTUATOR_RPWM, 0);
    if (lpwmOk) ledcWrite(Pins::ACTUATOR_LPWM, 0);
#else
    const bool rpwmOk = ledcSetup(BTS7960_RPWM_CHANNEL,
                                  BTS7960_PWM_FREQUENCY_HZ,
                                  BTS7960_PWM_RESOLUTION_BITS) > 0.0;
    const bool lpwmOk = ledcSetup(BTS7960_LPWM_CHANNEL,
                                  BTS7960_PWM_FREQUENCY_HZ,
                                  BTS7960_PWM_RESOLUTION_BITS) > 0.0;
    if (rpwmOk) ledcAttachPin(Pins::ACTUATOR_RPWM, BTS7960_RPWM_CHANNEL);
    if (lpwmOk) ledcAttachPin(Pins::ACTUATOR_LPWM, BTS7960_LPWM_CHANNEL);
    btsPwmReady = rpwmOk && lpwmOk;
    if (btsPwmReady) {
        ledcWrite(BTS7960_RPWM_CHANNEL, 0);
        ledcWrite(BTS7960_LPWM_CHANNEL, 0);
    }
#endif

    if (!btsPwmReady) {
        digitalWrite(Pins::ACTUATOR_RPWM, LOW);
        digitalWrite(Pins::ACTUATOR_LPWM, LOW);
        terminal.println("ОШИБКА: не удалось настроить PWM RPWM/LPWM BTS7960.");
        return false;
    }

    terminal.println("BTS7960 PWM GPIO21/22: 20 кГц, 8 бит; R_EN/L_EN подключены к 3,3 В.");
    return true;
}

void writeBts7960Pwm(uint8_t rpwm, uint8_t lpwm) {
    if (!btsPwmReady) return;
    // Защита от одновременного включения обоих направлений.
    if (rpwm > 0 && lpwm > 0) {
        rpwm = 0;
        lpwm = 0;
    }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(Pins::ACTUATOR_RPWM, rpwm);
    ledcWrite(Pins::ACTUATOR_LPWM, lpwm);
#else
    ledcWrite(BTS7960_RPWM_CHANNEL, rpwm);
    ledcWrite(BTS7960_LPWM_CHANNEL, lpwm);
#endif
}

void forceBts7960Safe() {
    // R_EN/L_EN постоянно HIGH, поэтому безопасное состояние — нулевые PWM.
    if (btsPwmReady) {
        writeBts7960Pwm(0, 0);
    } else {
        digitalWrite(Pins::ACTUATOR_RPWM, LOW);
        digitalWrite(Pins::ACTUATOR_LPWM, LOW);
    }
}

void startBts7960IoTest() {
    // Тестировать только при отключённых силовом питании и двигателе.
    if (!btsPwmReady) {
        terminal.println("BTS IO TEST невозможен: PWM GPIO21/22 не инициализирован.");
        return;
    }
    if (Config::ACTUATOR_OUTPUTS_ENABLED) {
        terminal.println("BTS IO TEST запрещён, пока включено обычное управление актуатором.");
        return;
    }

    btsIoTestActive = true;
    btsIoTestStage = 0;
    btsIoTestStageStartedMs = millis();
    writeBts7960Pwm(BTS7960_IO_TEST_DUTY, 0);
    terminal.println("BTS IO TEST: GPIO21=20кГц/25%, GPIO22=0%; затем будет проверен GPIO22.");
    terminal.println("ВАЖНО: питание VS силовой части BTS7960 и мотор отключить; это тест логических сигналов.");
}

void stopBts7960IoTest() {
    btsIoTestActive = false;
    btsIoTestStage = 0;
    forceBts7960Safe();
    terminal.println("BTS IO TEST остановлен; GPIO21/22=0.");
}

void serviceBts7960IoTest(uint32_t nowMs) {
    if (!btsIoTestActive) return;

    // R_EN/L_EN постоянно HIGH, поэтому двигатель при тесте должен быть отключён.
    if (nowMs - btsIoTestStageStartedMs < BTS7960_IO_TEST_STEP_MS) return;

    btsIoTestStageStartedMs = nowMs;
    if (btsIoTestStage == 0) {
        writeBts7960Pwm(0, BTS7960_IO_TEST_DUTY);
        btsIoTestStage = 1;
        terminal.println("BTS IO TEST: GPIO21=0%, GPIO22=20кГц/25%.");
        return;
    }

    stopBts7960IoTest();
    terminal.println("BTS IO TEST завершён. Проверены оба PWM-сигнала; силовой мост не разрешался.");
}

void updateBts7960Outputs(const ActuatorCommand& command,
                          bool globalPermit,
                          bool allInputsValid,
                          uint32_t nowMs) {
    if (btsIoTestActive) {
        serviceBts7960IoTest(nowMs);
        return;
    }

    // CH4 задаёт PWM по шкале 0…255; при потере связи PWM обнуляется.
    if (!btsPwmReady || !Config::ACTUATOR_OUTPUTS_ENABLED ||
        !Config::ACTUATOR_LIMITS_CONFIGURED || !globalPermit ||
        !allInputsValid || !command.valid ||
        (command.rpwm > 0 && command.lpwm > 0)) {
        forceBts7960Safe();
        return;
    }

    writeBts7960Pwm(command.rpwm, command.lpwm);
}

void setDirectOutputsSafe();

// Немедленно запрещаем выходы и сбрасываем программные контуры
// перед изменением калибровки. После этого требуется новая нейтральная
// выдержка, прежде чем радиоуправление снова получит разрешение.
bool disarmForCalibrationChange() {
    forceBts7960Safe();
    setDirectOutputsSafe();
    relayController.forceInactive();
    driveController.reset();
    brushController.reset();
    actuatorController.reset();
    radioSafety.reset();
    brushRadioSafety.reset();
    return true;
}

bool disarmForAxisParameterChange() {
    return disarmForCalibrationChange();
}
void printChannel(const char* name,
                  uint8_t index,
                  const RadioChannelReading& channel) {
    terminal.print(name);
    terminal.print('=');

    if (!channel.valid) {
        terminal.print("INVALID");
        if (channel.pulseUs != 0) {
            terminal.print(" last=");
            terminal.print(channel.pulseUs);
            terminal.print("us age=");
            terminal.print(channel.ageMs);
            terminal.print("ms");
        }
        return;
    }

    terminal.print(channel.pulseUs);
    terminal.print("us");

    if (radioCalibration.isReady()) {
        const CalibratedChannel calibrated = radioCalibration.normalize(index, channel);
        terminal.print(" [");
        if (calibrated.valid) {
            terminal.print(calibrated.value, 3);
        } else {
            terminal.print("INVALID");
        }
        terminal.print(']');
    } else {
        terminal.print(" [UNCAL]");
    }
}

bool captureNeutralCenters(char* errorMessage, size_t errorMessageSize) {
    if (errorMessage == nullptr || errorMessageSize == 0) {
        return false;
    }
    errorMessage[0] = '\0';

    const auto fail = [errorMessage, errorMessageSize](const char* reason) {
        snprintf(errorMessage, errorMessageSize, "%s", reason);
        return false;
    };

    // Перед измерением снимаем ARM, обнуляем DAC гусениц и выключаем щётку.
    // При ошибке измерения старый профиль не уничтожается: постоянная
    // блокировка и новая калибровка начинаются только после успешного замера.
    if (!disarmForCalibrationChange()) {
        return fail("Измерение не начато: не удалось перевести выходы в безопасное состояние.");
    }

    constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
    uint32_t sums[4] = {0, 0, 0, 0};
    uint16_t minimums[4] = {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
    uint16_t maximums[4] = {0, 0, 0, 0};
    uint16_t samples = 0;

    terminal.println("Измерение центра только CH1–CH4. CH7 и CH8 не калибруются.");
    const uint32_t startMs = millis();

    while (millis() - startMs < Config::RADIO_CENTER_CAPTURE_MS) {
        const RadioSnapshot snapshot = radioInput.read();

        // CH7 (PWM) и CH8 (SBUS) не входят в эту проверку: они только измеряются.
        if (snapshot.ch3ReceiverFailsafe) {
            snprintf(errorMessage, errorMessageSize,
                     "Приёмник в Fail-safe: физический CH3=%u мкс (ожидается около 900 мкс). Центр не измерен.",
                     static_cast<unsigned int>(snapshot.ch3.pulseUs));
            terminal.println(errorMessage);
            return false;
        }

        if (!snapshot.calibrationInputsValid()) {
            const RadioChannelReading* readings[4] = {
                &snapshot.ch1, &snapshot.ch2, &snapshot.ch3, &snapshot.ch4
            };
            for (uint8_t i = 0; i < 4; ++i) {
                const RadioChannelReading& reading = *readings[i];
                if (!reading.valid) {
                    if (reading.pulseUs != 0) {
                        snprintf(errorMessage, errorMessageSize,
                                 "CH%u: PWM невалиден — %u мкс, возраст %lu мс. Проверьте сигнал и GPIO.",
                                 static_cast<unsigned int>(i + 1U),
                                 static_cast<unsigned int>(reading.pulseUs),
                                 static_cast<unsigned long>(reading.ageMs));
                    } else {
                        snprintf(errorMessage, errorMessageSize,
                                 "Нет PWM на CH%u. Проверьте приёмник, провод и GPIO.",
                                 static_cast<unsigned int>(i + 1U));
                    }
                    terminal.println(errorMessage);
                    return false;
                }
            }
            return fail("Нет корректного PWM на CH1–CH4.");
        }

        const uint16_t values[4] = {
            snapshot.ch1.pulseUs, snapshot.ch2.pulseUs,
            snapshot.ch3.pulseUs, snapshot.ch4.pulseUs
        };
        for (uint8_t i = 0; i < 4; ++i) {
            sums[i] += values[i];
            if (values[i] < minimums[i]) minimums[i] = values[i];
            if (values[i] > maximums[i]) maximums[i] = values[i];
        }

        ++samples;
        delay(SAMPLE_INTERVAL_MS);
    }

    if (samples < 50) {
        return fail("Недостаточно измерений центра. Проверьте частоту PWM и подключение приёмника.");
    }

    uint16_t centers[4];
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t jitter = maximums[i] - minimums[i];
        if (jitter > Config::RADIO_CENTER_MAX_JITTER_US) {
            snprintf(errorMessage, errorMessageSize,
                     "CH%u нестабилен: разброс %u мкс, допускается до %u мкс. Проверьте помехи и стики.",
                     static_cast<unsigned int>(i + 1U),
                     static_cast<unsigned int>(jitter),
                     static_cast<unsigned int>(Config::RADIO_CENTER_MAX_JITTER_US));
            terminal.println(errorMessage);
            return false;
        }
        centers[i] = static_cast<uint16_t>((sums[i] + samples / 2U) / samples);
    }

    // Только теперь, когда все четыре центра измерены и проверены,
    // фиксируем начало новой калибровки в NVS. До этого старый профиль сохранён.
    if (!markCalibrationChangesPending()) {
        return fail("Центр измерен, но не удалось записать блокировку калибровки в NVS. Старый профиль не изменён.");
    }

    if (!radioCalibration.setCenters(centers)) {
        // В случае неожиданного отказа setCenters не оставляем новую блокировку,
        // если NVS позволяет вернуть прежнее состояние.
        clearCalibrationChangesPending();
        return fail("Измеренные значения CH1–CH4 не удалось принять. Проверьте диапазон PWM.");
    }

    terminal.println("Центр записан для CH1–CH4; CH7 и CH8 не калибруются.");
    for (uint8_t i = 0; i < 4; ++i) {
        terminal.print("CH");
        terminal.print(i + 1);
        terminal.print(" center=");
        terminal.print(centers[i]);
        terminal.println(" us");
    }
    terminal.println("Следующая команда: cal range start");
    return true;
}


bool initializeDirectOutputs() {
    // Сразу выставляем нулевой уровень на встроенных ЦАП и выключаем щётку.
    dacWrite(Pins::TRACK_LEFT_DAC, 0);
    dacWrite(Pins::TRACK_RIGHT_DAC, 0);
    // Keep the brush-enable line pulled down during GPIO setup, then drive LOW.
    pinMode(Pins::BRUSH_ENABLE, INPUT_PULLDOWN);
    digitalWrite(Pins::BRUSH_ENABLE, LOW);
    pinMode(Pins::BRUSH_ENABLE, OUTPUT);
    digitalWrite(Pins::BRUSH_ENABLE, LOW);

    lastLeftDacCode = 0;
    lastRightDacCode = 0;
    lastBrushOutputActive = false;
    directOutputsReady = true;
    return true;
}

float speedLimitScaleFromRadio(const RadioChannelReading& channel) {
    if (!channel.valid) {
        return 0.0f;
    }

    const uint16_t boundedPulse = static_cast<uint16_t>(
        constrain(channel.pulseUs,
                  Config::RADIO_SPEED_LIMIT_MIN_US,
                  Config::RADIO_SPEED_LIMIT_MAX_US));
    const uint16_t inputRange =
        Config::RADIO_SPEED_LIMIT_MAX_US - Config::RADIO_SPEED_LIMIT_MIN_US;
    if (inputRange == 0) {
        return 0.0f;
    }

    return static_cast<float>(boundedPulse - Config::RADIO_SPEED_LIMIT_MIN_US) /
           static_cast<float>(inputRange);
}

uint8_t dacMaxCodeFromRadio(const RadioChannelReading& channel) {
    const float knob = channel.valid ? speedLimitScaleFromRadio(channel) : 0.0f;
    const float maxVoltage = Config::TRACK_DAC_MAX_VOLTAGE_MIN + knob *
        (Config::TRACK_DAC_MAX_VOLTAGE_MAX - Config::TRACK_DAC_MAX_VOLTAGE_MIN);
    const float boundedVoltage = constrain(
        maxVoltage, 0.0f, Config::ESP32_DAC_MAX_VOLTAGE);
    return static_cast<uint8_t>(lroundf(
        (boundedVoltage / Config::ESP32_DAC_MAX_VOLTAGE) * 255.0f));
}

uint8_t trackSpeedToDacCode(float speed, uint8_t maxCode) {
    if (!isfinite(speed)) {
        return 0;
    }

    const float magnitude = constrain(fabsf(speed), 0.0f, 1.0f);
    const float threshold = Config::RELAY_CHANNEL_REVERSE_THRESHOLD;
    if (magnitude <= threshold) {
        return 0;
    }

    // После нейтральной полосы команда плавно масштабируется до предела CH8.
    const float effectiveSpeed = (magnitude - threshold) / (1.0f - threshold);
    return static_cast<uint8_t>(lroundf(effectiveSpeed * maxCode));
}

void setDirectOutputsSafe() {
    dacWrite(Pins::TRACK_LEFT_DAC, 0);
    dacWrite(Pins::TRACK_RIGHT_DAC, 0);
    digitalWrite(Pins::BRUSH_ENABLE, LOW);
    lastLeftDacCode = 0;
    lastRightDacCode = 0;
    lastBrushOutputActive = false;
}

bool updateRadioDacOutputs(const DriveCommand& drive,
                           const BrushCommand& brush,
                           const RadioChannelReading& ch8,
                           bool permitted,
                           bool brushPermitted,
                           bool brushSwitchActive,
                           bool sbusLinkValid,
                           uint32_t nowMs) {
    if (!directOutputsReady) {
        setDirectOutputsSafe();
        return false;
    }

    // Потеря сигнала или общего разрешения немедленно гасит все прямые выходы.
    if (!permitted || !sbusLinkValid) {
        setDirectOutputsSafe();
        return true;
    }

    // GPIO18 is a digital ENABLE, not the brush speed command. The physical
    // CH3 neutral/off position must drop it immediately; never wait for the
    // BrushController speed ramp to decay. The ramp remains active for reversals.
    const bool brushOn = brushEnableRequested(
        brush, brushPermitted, brushSwitchActive,
        Config::BRUSH_ACTIVATION_THRESHOLD);
    if (!brushOn) {
        digitalWrite(Pins::BRUSH_ENABLE, LOW);
        lastBrushOutputActive = false;
    }

    if (nowMs - lastOutputUpdateMs < Config::OUTPUT_UPDATE_INTERVAL_MS) {
        return true;
    }
    lastOutputUpdateMs = nowMs;

    const uint8_t maxCode = dacMaxCodeFromRadio(ch8);
    const uint8_t leftCode = trackSpeedToDacCode(drive.left, maxCode);
    const uint8_t rightCode = trackSpeedToDacCode(drive.right, maxCode);

    dacWrite(Pins::TRACK_LEFT_DAC, leftCode);
    dacWrite(Pins::TRACK_RIGHT_DAC, rightCode);
    digitalWrite(Pins::BRUSH_ENABLE, brushOn ? HIGH : LOW);

    lastLeftDacCode = leftCode;
    lastRightDacCode = rightCode;
    lastBrushOutputActive = brushOn;

    return true;
}
void printCalibrationStatus() {
    terminal.println();
    terminal.print("Калибровка: ");
    terminal.println(radioCalibration.isReady() ? "ГОТОВА" : "НЕ ЗАВЕРШЕНА");

    if (radioCalibration.isCapturingRange()) {
        terminal.println("Сбор крайних значений: АКТИВЕН");
    }

    for (uint8_t i = 0; i < 4; ++i) {
        const AxisCalibration& axis = radioCalibration.getAxis(i);
        terminal.print("CH");
        terminal.print(i + 1);
        terminal.print(": min=");
        terminal.print(axis.minUs);
        terminal.print(" center=");
        terminal.print(axis.centerUs);
        terminal.print(" max=");
        terminal.print(axis.maxUs);
        terminal.print(" deadband=");
        terminal.print(axis.deadband, 3);
        terminal.print(" invert=");
        terminal.println(axis.inverted ? "ON" : "OFF");
    }
    terminal.println();
}

void printHelp() {
    terminal.println();
    terminal.println("Команды калибровки:");
    terminal.println("  help                         - показать команды");
    terminal.println("  cal status                   - показать настройки");
    terminal.println("  cal center                   - измерить нейтраль всех CH1-CH4 (2 секунды)");
    terminal.println("  cal range start              - начать запись минимумов и максимумов");
    terminal.println("  cal range stop               - завершить проверку диапазонов");
    terminal.println("  cal deadband <1-4> <значение> - CH3: 0.25–0.40; остальные каналы: 0.00–0.20");
    terminal.println("  cal invert <1-4> <on|off>    - инвертировать направление канала");
    terminal.println("  cal save                     - сохранить калибровку в NVS");
    terminal.println("  cal reset                    - удалить сохранённую калибровку");
    terminal.println("  bts io test                  - проверить PWM GPIO21/22 при отключённых VS и моторе");
    terminal.println("  bts io stop                  - остановить тест BTS7960 и установить безопасные уровни");
    terminal.println();
    terminal.println("Порядок: cal center -> cal range start -> пройти полный ход каждого органа");
    terminal.println("управления -> cal range stop -> cal status -> cal save.");
    terminal.println("Во время cal range start двигайте каждый орган до обоих крайних положений.");
    terminal.println();
}

void handleCommand(const char* rawCommand) {
    String command(rawCommand);
    command.trim();
    command.toLowerCase();

    if (command.length() == 0) return;

    if (command == "help" || command == "cal help") {
        printHelp();
        return;
    }

    if (command == "cal status") {
        printCalibrationStatus();
        return;
    }

    if (command == "bts io test") {
        startBts7960IoTest();
        return;
    }

    if (command == "bts io stop") {
        stopBts7960IoTest();
        return;
    }

    if (command == "cal center") {
        char centerErrorMessage[192] = {0};
        if (!captureNeutralCenters(centerErrorMessage, sizeof(centerErrorMessage))) {
            terminal.println(centerErrorMessage);
        }
        return;
    }

    if (command == "cal range start") {
        if (!radioCalibration.hasCenters()) {
            terminal.println("Сначала выполните успешную команду cal center.");
            return;
        }
        if (!disarmForCalibrationChange()) {
            terminal.println("Сбор диапазонов запрещён: DAC не подтвердили ноль.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (!radioCalibration.beginRangeCapture()) {
            terminal.println("Сначала выполните успешную команду cal center.");
            return;
        }
        lastRangeNoticeMs = millis();
        terminal.println("Сбор диапазонов начат. Медленно переместите CH1-CH4 до обоих крайних положений.");
        terminal.println("Когда все четыре канала прошли полный ход, отправьте: cal range stop");
        return;
    }

    if (command == "cal range stop") {
        if (!radioCalibration.isCapturingRange()) {
            terminal.println("Сбор диапазонов не запущен. Выполните cal range start.");
            return;
        }
        if (!disarmForCalibrationChange()) {
            terminal.println("Проверка диапазона остановлена: DAC не подтвердили ноль; калибровка заблокирована.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (radioCalibration.finishRangeCapture()) {
            terminal.println("Диапазоны проверены. Выполните cal status, затем cal save.");
        } else {
            terminal.println("ОШИБКА: диапазон одного или нескольких каналов недостаточен либо нейтраль не находится между крайними значениями.");
            terminal.println("Повторите cal range start и пройдите полный ход каждого органа управления.");
        }
        return;
    }

    if (command == "cal save") {
        if (!radioCalibration.isReady()) {
            terminal.println("Сохранение невозможно: сначала завершите cal center и cal range.");
            return;
        }
        // Запись NVS может временно задержать цикл: сохраняем только после
        // снятия ARM и принудительного отключения доступных релейных выходов.
        if (!disarmForCalibrationChange()) {
            terminal.println("Сохранение отменено: DAC не подтвердили ноль, калибровка заблокирована.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (radioCalibration.save() && clearCalibrationChangesPending()) {
            terminal.println("Калибровка сохранена во внутреннюю память ESP32 (NVS); блокировка снята.");
        } else {
            terminal.println("ОШИБКА: калибровка не готова или запись в NVS не удалась. Выполните cal status.");
        }
        return;
    }

    if (command == "cal reset") {
        disarmForCalibrationChange();
        if (!markCalibrationChangesPending()) {
            return;
        }
        const bool nvsCleared = radioCalibration.reset();
        if (nvsCleared) {
            terminal.println("Калибровка удалена из NVS и из оперативной памяти.");
        } else {
            terminal.println("ВНИМАНИЕ: калибровка очищена из RAM, но очистка NVS не подтверждена.");
        }
        return;
    }

    int channelNumber = 0;
    float deadband = 0.0f;
    if (sscanf(command.c_str(), "cal deadband %d %f", &channelNumber, &deadband) == 2) {
        if (channelNumber < 1 || channelNumber > 4) {
            terminal.println("Номер канала должен быть от 1 до 4.");
        } else {
            const float minAllowed = channelNumber == 3 ? 0.25f : 0.0f;
            const float maxAllowed = channelNumber == 3 ? 0.40f : 0.20f;
            if (!radioCalibration.isReady()) {
                terminal.println("Сначала выполните полную калибровку каналов.");
                return;
            }
            if (!isfinite(deadband) || deadband < minAllowed || deadband > maxAllowed) {
                terminal.println(channelNumber == 3
                    ? "Ошибка: для CH3 мёртвая зона должна быть 0.25–0.40."
                    : "Ошибка: для CH1/CH2/CH4 мёртвая зона должна быть 0.00–0.20.");
                return;
            }
            // Сначала снять разрешение и подтвердить нулевые значения DAC.
            if (!disarmForCalibrationChange()) {
                terminal.println("Изменение отменено: DAC не подтвердили ноль.");
                return;
            }
            if (!markCalibrationChangesPending()) {
                return;
            }
            if (radioCalibration.setDeadband(
                    static_cast<uint8_t>(channelNumber - 1), deadband)) {
                terminal.println("Мёртвая зона изменена. Для сохранения выполните cal save.");
            } else {
                terminal.println(channelNumber == 3
                    ? "Ошибка: для CH3 мёртвая зона должна быть 0.25–0.40."
                    : "Ошибка: для CH1/CH2/CH4 мёртвая зона должна быть 0.00–0.20.");
            }
        }
        return;
    }

    char invertText[8] = {0};
    if (sscanf(command.c_str(), "cal invert %d %7s", &channelNumber, invertText) == 2) {
        if (channelNumber < 1 || channelNumber > 4) {
            terminal.println("Номер канала должен быть от 1 до 4.");
        } else {
            String state(invertText);
            if (state == "on" || state == "1" ||
                state == "off" || state == "0") {
                if (!radioCalibration.isReady()) {
                    terminal.println("Сначала выполните полную калибровку каналов.");
                    return;
                }
                if (!disarmForCalibrationChange()) {
                    terminal.println("Изменение отменено: DAC не подтвердили ноль.");
                    return;
                }
                if (!markCalibrationChangesPending()) {
                    return;
                }
                const bool inverted = (state == "on" || state == "1");
                radioCalibration.setInverted(
                    static_cast<uint8_t>(channelNumber - 1), inverted);
                terminal.print("Инверсия ");
                terminal.print(inverted ? "включена" : "выключена");
                terminal.println(". Для сохранения выполните cal save.");
            } else {
                terminal.println("Укажите on или off.");
            }
        }
        return;
    }

    terminal.println("Неизвестная команда. Введите help.");
}

void pollSerialCommands() {
    while (terminal.available() > 0) {
        const char ch = static_cast<char>(terminal.read());

        if (ch == '\r') continue;

        if (ch == '\n') {
            commandBuffer[commandLength] = '\0';
            handleCommand(commandBuffer);
            commandLength = 0;
            continue;
        }

        if (commandLength < sizeof(commandBuffer) - 1) {
            commandBuffer[commandLength++] = ch;
        } else {
            commandLength = 0;
            terminal.println("Команда слишком длинная. Введите help.");
        }
    }
}
} // namespace

void setup() {
    systemStartupMs = millis();

    // Полностью отключаем сообщения ESP-IDF; текстовый вывод приложения
    // дополнительно подавляется через TerminalOutputDisabled.
    esp_log_level_set("*", ESP_LOG_NONE);

    releasePowerStagePins();
    initializeDirectOutputs();

    // Реле реверса сразу переводятся в безопасное состояние.
    relayController.begin();

    const bool serviceWifiJumperInstalled = readServiceWifiJumperAtStartup();

    terminal.begin(Config::SERIAL_BAUD);
    delay(150);
    beginBts7960Pwm();
    radioInput.begin();
    servoOutput.begin();

    bool persistentCalibrationLock = false;
    const bool persistentLockRead = readPersistentCalibrationLock(persistentCalibrationLock);

    if (!persistentLockRead) {
        // Неизвестное состояние NVS — безопасно блокируем все приводы.
        calibrationChangesPending = true;
        radioCalibration.invalidate();
        writePersistentCalibrationLock(true);
        terminal.println("ОШИБКА чтения статуса калибровки в NVS. Работа заблокирована по безопасному режиму.");
    } else {
        // Сначала пробуем загрузить ПОЛНОСТЬЮ сохранённый профиль. Маркер версии
        // записывается последним в RadioCalibration::save(), поэтому успешная
        // load() подтверждает целостный профиль из NVS.
        const bool savedProfileLoaded = radioCalibration.load();

        if (persistentCalibrationLock && savedProfileLoaded) {
            // Если питание пропало посреди мастера калибровки, не оставляем
            // машину навсегда DISARM: восстанавливаем предыдущий проверенный
            // профиль. Незавершённые изменения RAM после перезапуска уже потеряны.
            if (clearCalibrationChangesPending()) {
                terminal.println("Восстановлен последний полностью сохранённый профиль калибровки; незавершённые изменения отброшены.");
            } else {
                radioCalibration.invalidate();
                terminal.println("ОШИБКА: проверенный профиль найден, но блокировку NVS снять не удалось. Приводы остаются заблокированы.");
            }
        } else if (persistentCalibrationLock) {
            // Нет целого сохранённого профиля: нельзя включать приводы по догадке.
            calibrationChangesPending = true;
            radioCalibration.invalidate();
            terminal.println("Есть незавершённая калибровка и нет действующего сохранённого профиля. Требуется полная калибровка CH1–CH4.");
        } else if (savedProfileLoaded) {
            calibrationChangesPending = false;
            terminal.println("Сохранённая калибровка загружена из NVS.");
        } else {
            calibrationChangesPending = false;
            terminal.println("Калибровка не найдена или недействительна. Требуется полная калибровка CH1–CH4; приводы заблокированы.");
        }
    }

    terminal.println();
    terminal.println("Гусеничная платформа: калибровка радиоуправления MC8RE-V2");
    terminal.println("Входы радио: logical CH1 <- GPIO35 (physical CH2), logical CH2 <- GPIO34 (physical CH1).");
    terminal.println("Назначение: CH1 -> STEERING | CH2 -> THROTTLE | CH3 -> BRUSH | CH4 -> ACTUATOR.");
    terminal.println("CH3 brush switch: negative / neutral / positive; neutral band +/-25%.");
    terminal.println("Нормализованные значения доступны только после успешной калибровки.");
    terminal.println("SSR1->LEFT_TRACK GPIO16 | SSR2->RIGHT_TRACK GPIO17 | SSR3->BRUSH_DIRECTION GPIO13.");
    terminal.println(Config::RELAY_GPIO_OUTPUTS_ENABLED
                       ? "SSR GPIO outputs ENABLED (bench): GPIO16/17/13."
                       : "SSR GPIO outputs DISABLED: pins remain INPUT.");
    terminal.println(Config::BENCH_TEST_MODE
                       ? "BENCH MODE: SSR1-SSR3 enabled; actuator PWM remains zero until safety gates open."
                       : "NORMAL MODE: actuator PWM is protected by radio safety gates.");
    terminal.println("Гусеницы: CH1/CH2 -> Tank Mixing -> встроенные DAC GPIO25/26 (0..3,3 В).");
    terminal.println("Щётка: GPIO18 HIGH/LOW от CH3; SSR3 GPIO13 задаёт направление.");
    terminal.println("BTS7960: RPWM=GPIO21, LPWM=GPIO22; R_EN/L_EN подключены к 3,3 В.");
    terminal.println(Config::ACTUATOR_OUTPUTS_ENABLED && Config::ACTUATOR_LIMITS_CONFIGURED
                       ? "BTS7960 CH4 radio control ENABLED: full proportional PWM range."
                       : "BTS7960 actuator output DISABLED by configuration.");
    terminal.println("Старт: ARM после валидных PWM CH1-CH4, отсутствия SBUS failsafe и нейтрали 250 мс. CH4 актуатора дополнительно заблокирован первые 2 с.");
    terminal.println("После потери сигнала/изменения калибровки повторный ARM только после нейтрали 250 мс.");
    terminal.println("SSR polarity: ACTIVE LOW (bench assumption); idle=HIGH, active=LOW.");
    terminal.println("Перед движением стиков проверьте, что при старте все SSR не активны.");
    printHelp();

    if (serviceWifiJumperInstalled) {
        terminal.println("Сервисная перемычка GPIO14-GND обнаружена: запускаю Wi-Fi и веб-калибровку.");
        webServiceEnabled = webServerBegin();
        if (!webServiceEnabled) {
            webServerDisable();
            terminal.println("ОШИБКА: сервисная точка доступа не запущена.");
        }
    } else {
        webServiceEnabled = false;
        webServerDisable();
        terminal.println("Сервисная перемычка не установлена: Wi-Fi и веб-интерфейс выключены.");
    }
}

// Печать диагностических данных вынесена из loop(), чтобы цикл управления
// оставался коротким и в нём было видно только последовательность обработки.
void printDiagnostics(const RadioSnapshot& snapshot,
                     const RadioSafetyStatus& safety,
                     const DriveCommand& drive,
                     const RelayOutputState& relays,
                     const BrushCommand& brush,
                     const ActuatorCommand& actuator,
                     const CalibratedChannel& actuatorInput) {
    printChannel("CH1", 0, snapshot.ch1);
    terminal.print(" | ");
    printChannel("CH2", 1, snapshot.ch2);
    terminal.print(" | ");
    printChannel("CH3", 2, snapshot.ch3);
    terminal.print(" | ");
    printChannel("CH4", 3, snapshot.ch4);

    terminal.print(" | CH1-CH4 valid: ");
    terminal.print(snapshot.allChannelsValid ? "YES" : "NO");
    terminal.print(" | SBUS_FAILSAFE=");
    terminal.print(snapshot.sbusFailsafe ? "YES" : "NO");
    terminal.print(" | SBUS_FRAME_LOST=");
    terminal.print(snapshot.sbusFrameLost ? "YES" : "NO");
    terminal.print(" | CH3_PWM_FAILSAFE=");
    terminal.print(snapshot.ch3ReceiverFailsafe ? "YES" : "NO");
    terminal.print(" | CH3_PWM_OUT_OF_RANGE=");
    terminal.print(snapshot.ch3PulseOutOfRange ? "YES" : "NO");
    terminal.print(" | SAFETY=");

    switch (safety.state) {
        case RadioSafetyState::WAIT_FOR_VALID_INPUTS:
            terminal.print("WAIT_FOR_VALID_INPUTS"); break;
        case RadioSafetyState::WAIT_FOR_NEUTRAL:
            terminal.print("WAIT_FOR_NEUTRAL"); break;
        case RadioSafetyState::ARMING_NEUTRAL:
            terminal.print("ARMING_NEUTRAL"); break;
        case RadioSafetyState::ARMED:
            terminal.print("ARMED"); break;
        case RadioSafetyState::SIGNAL_LOST:
            terminal.print("SIGNAL_LOST"); break;
    }

    terminal.print(" neutral_ms=");
    terminal.print(safety.neutralStableMs);
    terminal.print(" | DRIVE ");
    if (drive.valid) {
        terminal.print("L=");
        terminal.print(drive.left, 3);
        terminal.print(" R=");
        terminal.println(drive.right, 3);
    } else {
        terminal.println("BLOCKED (GLOBAL SAFETY / CH1 / CH2)");
    }

    terminal.print(" | SSR_OUTPUT_GATE=");
    terminal.print(relays.outputsPermitted ? "OPEN" : "CLOSED");
    terminal.print(" SSR1_LEFT_TRACK_GPIO16=");
    terminal.print(relays.ch1Reverse ? "ACTIVE" : "INACTIVE");
    terminal.print(" SSR2_RIGHT_TRACK_GPIO17=");
    terminal.print(relays.ch2Reverse ? "ACTIVE" : "INACTIVE");
    terminal.print(" SSR3_CH3_GPIO13=");
    terminal.print(relays.ch3Reverse ? "ACTIVE" : "INACTIVE");
    terminal.print(" | DIRECT_OUTPUTS LEFT_DAC_GPIO25=");
    terminal.print(lastLeftDacCode);
    terminal.print(" RIGHT_DAC_GPIO26=");
    terminal.print(lastRightDacCode);
    terminal.print(" BRUSH_GPIO18=");
    terminal.println(lastBrushOutputActive ? "HIGH" : "LOW");

    terminal.print("BRUSH ");
    if (brush.valid) {
        terminal.print("GPIO18=");
        terminal.print(lastBrushOutputActive ? "HIGH" : "LOW");
        terminal.print(" SSR3_REVERSE_REQUEST=");
        terminal.print(brush.reverse ? "ON" : "OFF");
        terminal.print(" STATE=");

        switch (brush.state) {
            case BrushState::IDLE: terminal.println("IDLE"); break;
            case BrushState::RUNNING: terminal.println("RUNNING"); break;
            case BrushState::RAMPING_DOWN_FOR_REVERSAL: terminal.println("RAMP_DOWN"); break;
            case BrushState::STOP_DWELL: terminal.println("STOP_DWELL"); break;
            case BrushState::CONTACT_SETTLE: terminal.println("CONTACT_SETTLE"); break;
        }
    } else {
        terminal.println("BLOCKED (GLOBAL SAFETY / CH3)");
    }

    terminal.print("ACTUATOR CH4_REQUEST=");
    if (actuatorInput.valid && snapshot.ch4.valid) {
        terminal.print(actuatorInput.value, 3);
    } else {
        terminal.print("INVALID");
    }
    terminal.print(" DIRECTION=");
    terminal.print(actuator.direction);
    terminal.print(" RPWM_CMD=");
    terminal.print(actuator.rpwm);
    terminal.print(" LPWM_CMD=");
    terminal.print(actuator.lpwm);
    terminal.print(" ENABLE_REQUEST=");
    terminal.print(actuator.enable ? "ON" : "OFF");
    terminal.print(" STATE=");

    switch (actuator.state) {
        case ActuatorState::STOPPED: terminal.println("STOPPED"); break;
        case ActuatorState::EXTENDING: terminal.println("EXTENDING"); break;
        case ActuatorState::RETRACTING: terminal.println("RETRACTING"); break;
        case ActuatorState::RAMP_DOWN: terminal.println("RAMP_DOWN"); break;
        case ActuatorState::DIRECTION_DEADTIME: terminal.println("DIRECTION_DEADTIME"); break;
        case ActuatorState::BLOCKED_SIGNAL: terminal.println("BLOCKED_SIGNAL"); break;
        case ActuatorState::BLOCKED_GLOBAL_SAFETY: terminal.println("BLOCKED_GLOBAL_SAFETY"); break;
        case ActuatorState::BLOCKED_LIMITS_NOT_CONFIGURED:
            terminal.println("BLOCKED_LIMITS_NOT_CONFIGURED"); break;
        case ActuatorState::BLOCKED_LIMIT: terminal.println("BLOCKED_LIMIT"); break;
        case ActuatorState::FAULT_BOTH_LIMITS: terminal.println("FAULT_BOTH_LIMITS"); break;
    }
}


void processWebCalibrationCommands() {
    WebCalibrationCommand command{};
    if (!webServerTakeCalibrationCommand(command)) {
        return;
    }

    bool success = false;
    const char* message = "Неизвестная команда калибровки.";
    char centerErrorMessage[192] = {0};

    switch (command.type) {
        case WebCalibrationCommandType::CENTER:
            success = captureNeutralCenters(centerErrorMessage, sizeof(centerErrorMessage));
            message = success
                ? "Центр CH1–CH4 измерен. CH7 только отображается; CH8 задаёт предел тяговых DAC. Теперь соберите MIN/MAX CH1–CH4."
                : (centerErrorMessage[0] != '\0'
                    ? centerErrorMessage
                    : "Ошибка измерения центра CH1–CH4. Проверьте PWM и DAC.");
            break;

        case WebCalibrationCommandType::RANGE_START:
            if (!radioCalibration.hasCenters()) {
                message = "Сначала измерьте центр всех четырёх каналов.";
                break;
            }
            if (!disarmForCalibrationChange()) {
                message = "Ошибка: DAC не подтвердили ноль. Проверка и управление заблокированы.";
                break;
            }
            if (!markCalibrationChangesPending()) {
                message = "Не удалось сохранить блокировку в NVS. Операция отменена.";
                break;
            }
            if (radioCalibration.beginRangeCapture()) {
                lastRangeNoticeMs = millis();
                success = true;
                message = "Сбор диапазонов начат. Проведите каждый канал через оба крайних положения.";
            } else {
                message = "Сначала успешно измерьте центр всех четырёх каналов.";
            }
            break;

        case WebCalibrationCommandType::RANGE_STOP:
            if (!radioCalibration.isCapturingRange()) {
                message = "Сбор диапазонов не запущен. Сначала нажмите «Начать сбор диапазонов».";
                break;
            }
            if (!disarmForCalibrationChange()) {
                message = "Ошибка: DAC не подтвердили ноль. Диапазоны не приняты.";
                break;
            }
            if (!markCalibrationChangesPending()) {
                message = "Не удалось сохранить блокировку в NVS. Диапазоны не приняты.";
                break;
            }
            success = radioCalibration.finishRangeCapture();
            message = success
                ? "Диапазоны проверены. Проверьте значения и сохраните калибровку."
                : "Диапазон недостаточен или центр не находится между крайними значениями. Повторите сбор.";
            break;

        case WebCalibrationCommandType::SAVE:
            if (!disarmForCalibrationChange()) {
                message = "Ошибка: DAC не подтвердили ноль. Калибровка не сохранена.";
                break;
            }
            if (!markCalibrationChangesPending()) {
                message = "Не удалось сохранить блокировку в NVS. Калибровка не сохранена.";
                break;
            }
            if (!radioCalibration.save()) {
                success = false;
                message = "Не удалось сохранить: калибровка не готова или ошибка записи NVS.";
                break;
            }
            success = clearCalibrationChangesPending();
            message = success
                ? "Калибровка сохранена. Блокировка снята после записи профиля и проверки NVS."
                : "Профиль записан, но блокировка осталась. Повторите сохранение.";
            break;

        case WebCalibrationCommandType::RESET: {
            disarmForCalibrationChange();
            if (!markCalibrationChangesPending()) {
                message = "Не удалось сохранить блокировку в NVS. Сброс отменён.";
                break;
            }
            const bool nvsCleared = radioCalibration.reset();
            success = nvsCleared;
            message = nvsCleared
                ? "Калибровка удалена из NVS и оперативной памяти."
                : "Оперативная калибровка сброшена, но очистка NVS не подтверждена.";
            break;
        }

        case WebCalibrationCommandType::SET_AXIS: {
            if (command.channel < 1 || command.channel > 4) {
                message = "Неверный номер канала.";
                break;
            }
            if (!radioCalibration.isReady()) {
                message = "Сначала завершите калибровку всех четырёх каналов.";
                break;
            }

            const uint8_t channelIndex = static_cast<uint8_t>(command.channel - 1U);
            const AxisCalibration previousAxis = radioCalibration.getAxis(channelIndex);

            const bool deadbandApplied =
                radioCalibration.setDeadband(channelIndex, command.deadband);
            const bool inversionApplied = deadbandApplied &&
                radioCalibration.setInverted(channelIndex, command.inverted);

            if (!deadbandApplied || !inversionApplied) {
                // Недопустимая настройка не должна менять RAM или NVS.
                radioCalibration.setDeadband(channelIndex, previousAxis.deadband);
                radioCalibration.setInverted(channelIndex, previousAxis.inverted);
                message = "Недопустимые параметры. Предыдущие настройки канала сохранены.";
                break;
            }

            // Сначала гарантированно отключаем исполнительные выходы. NVS-профиль
            // сохраняется одной транзакцией ниже; промежуточный calLock не нужен:
            // старый профиль остаётся целым, пока новый не подтверждён commit.
            if (!disarmForAxisParameterChange()) {
                radioCalibration.setDeadband(channelIndex, previousAxis.deadband);
                radioCalibration.setInverted(channelIndex, previousAxis.inverted);
                message = "Не удалось перевести выходы в безопасное состояние.";
                break;
            }

            if (!radioCalibration.save()) {
                // При неудачном commit возвращаем настройки RAM к последнему
                // подтверждённому профилю; старый NVS-профиль не повреждаем.
                radioCalibration.setDeadband(channelIndex, previousAxis.deadband);
                radioCalibration.setInverted(channelIndex, previousAxis.inverted);
                message = "Ошибка атомарного сохранения NVS. Возвращены предыдущие настройки.";
                break;
            }

            success = true;
            message = "Настройки сохранены одной транзакцией. Остальные каналы не изменены; требуется нейтраль для повторного ARM.";
            break;
        }
    }

    terminal.printf("[WEB CAL] request=%lu result=%s: %s\n",
                  static_cast<unsigned long>(command.requestId),
                  success ? "OK" : "ERROR",
                  message);
    webServerReportCalibrationCommand(command.requestId, success, message);
}

void loop() {
    // HTTP-обработчики только ставят команды в очередь; выполнение — здесь, в основном цикле.
    processWebCalibrationCommands();

    // 1. Получить радиосигналы и сразу проверить наличие самой радиосвязи.
    pollSerialCommands();
    const RadioSnapshot snapshot = radioInput.read();
    const uint32_t nowMs = millis();
    const bool sbusLinkValid = snapshot.sbusFrameFresh &&
                               snapshot.ch8.valid && !snapshot.sbusFailsafe;
    // PWM CH7 может сохранять последнее значение после выключения передатчика.
    // Поэтому одного валидного импульса CH7 недостаточно: требуется исправный SBUS,
    // отсутствие устойчивой потери кадров и отсутствие PWM FailSafe CH3.
    const bool servoRadioPermit =
        sbusLinkValid &&
        !snapshot.sbusPersistentFrameLoss &&
        !snapshot.ch3ReceiverFailsafe &&
        !snapshot.ch3PulseOutOfRange;
    servoOutput.update(snapshot.ch7, servoRadioPermit);
    radioCalibration.updateRangeCapture(snapshot);

    // 2. Перевести логические CH1/CH2 в команды [-1; +1].
    // Перестановка физических GPIO выполнена на уровне RadioInput в pins.h:
    // logical CH1 reads GPIO35; logical CH2 reads GPIO34.
    const CalibratedChannel steering = radioCalibration.normalize(0, snapshot.ch1);
    const CalibratedChannel throttle = radioCalibration.normalize(1, snapshot.ch2);
    const CalibratedChannel brushInput = radioCalibration.normalize(2, snapshot.ch3);
    const CalibratedChannel actuatorInput = radioCalibration.normalize(3, snapshot.ch4);

    const bool allCalibratedInputsValid =
        snapshot.allChannelsValid &&
        steering.valid && throttle.valid && brushInput.valid && actuatorInput.valid;
    // PWM приёмника может оставаться правдоподобным после потери RF-связи.
    // Требуем свежий SBUS CH8 без failsafe, чтобы fail-safe PWM CH3 не включил щётку.
    // Один потерянный SBUS-кадр не должен защёлкивать блокировку всего управления.
    // Реальную потерю связи определяем по failsafe или отсутствию свежих SBUS-кадров.
    // A single SBUS frameLost is enough to stop the brush immediately.
    // PWM CH3 may retain its last active value after RF loss, so do not wait
    // for three consecutive lost frames before dropping GPIO18.
    // Re-enable only after SBUS recovers and CH3 is neutral for 250 ms.
    const bool brushRadioPermit = brushRadioSafety.update(
        sbusLinkValid, snapshot.sbusFrameLost,
        brushInput.valid, brushInput.value, nowMs);

    // 3. Общее разрешение: валидны все каналы и все органы управления
    // удерживаются в нейтрали заданное время после включения/потери сигнала.
    const RadioSafetyStatus safetyStatus = radioSafety.update(
        steering.value, throttle.value, brushInput.value, actuatorInput.value,
        allCalibratedInputsValid && sbusLinkValid,
        radioCalibration.isReady(), nowMs);

    const bool globalPermit =
        safetyStatus.armed && !calibrationChangesPending &&
        directOutputsReady;

    // 4. Рассчитать команды гусениц, щётки и актуатора. Физические DAC
    // управляются от радио только при валидных входах и разрешении безопасности.
    const DriveCommand drive = driveController.update(
        throttle.value, steering.value, nowMs,
        allCalibratedInputsValid && globalPermit);
    const BrushCommand brush = brushController.update(
        brushInput.value, nowMs,
        allCalibratedInputsValid && globalPermit && sbusLinkValid && brushRadioPermit);

    // CH4 напрямую задаёт направление и относительную скорость актуатора.
    // Крайние положения должны аппаратно ограничиваться встроенными концевиками актуатора.
    const ActuatorCommand actuator = actuatorController.update(
        actuatorInput.value, nowMs,
        allCalibratedInputsValid,
        Config::ACTUATOR_LIMITS_CONFIGURED,
        false, false,
        globalPermit && sbusLinkValid &&
            (nowMs - systemStartupMs >= Config::ACTUATOR_STARTUP_DELAY_MS));

    updateBts7960Outputs(actuator, globalPermit, allCalibratedInputsValid, nowMs);

    // 5. Сформировать команды только для используемых реле SSR1–SSR3.
    // Радиоканал CH4 остаётся отдельным входом актуатора, но реле не включает.
    const bool radioDacPermit =
        allCalibratedInputsValid && globalPermit && drive.valid;
    // CH3 in its calibrated neutral band is an immediate brush OFF command.
    // Do not derive GPIO18 from the slowly ramped BrushCommand speed.
    const bool brushSwitchActive = brushInput.valid && isfinite(brushInput.value) &&
        fabsf(brushInput.value) > Config::BRUSH_ACTIVATION_THRESHOLD;
    const bool directOutputsHealthy =
        updateRadioDacOutputs(drive, brush, snapshot.ch8, radioDacPermit,
                              brush.valid && brushRadioPermit, brushSwitchActive,
                              sbusLinkValid, nowMs);

    // В стендовом режиме проверка SSR не должна зависеть от выходов гусениц:
    // это позволяет отдельно проверить релейную плату. Глобальная радиоблокировка
    // и проверка валидности всех каналов остаются обязательными.
    // В рабочем режиме инициализация прямых выходов обязательна.
    const bool relayPermit = relayControlPermit(
        globalPermit, directOutputsHealthy, Config::BENCH_TEST_MODE);

    // CH8 ограничивает величину задания, но не блокирует команды реверса.
    const float relayLeftSpeed = drive.left;
    const float relayRightSpeed = drive.right;

    const RelayRequests relayRequests = mapRelayRequests(
        relayLeftSpeed, relayRightSpeed,
        brush.valid && brush.reverse,
        allCalibratedInputsValid && drive.valid,
        relayPermit,
        Config::RELAY_CHANNEL_REVERSE_THRESHOLD);

    const RelayOutputState relayState = relayController.update(relayRequests);

    // Телеметрия публикуется после расчёта выходов, чтобы веб-диагностика
    // показывала фактические команды последнего цикла управления.
    if (webServiceEnabled && nowMs - lastWebClientCheckMs >= 1000U) {
        lastWebClientCheckMs = nowMs;
        webClientConnected = webServerHasClients();
    }
    // Не собирать и не копировать веб-телеметрию, пока к точке доступа
    // никто не подключён. Для панели достаточно 4 обновлений в секунду.
    if (webServiceEnabled && webClientConnected &&
        nowMs - lastWebTelemetryMs >= Config::WEB_TELEMETRY_PUBLISH_INTERVAL_MS) {
        lastWebTelemetryMs = nowMs;

        const RadioChannelReading* rawChannels[4] = {
            &snapshot.ch1, &snapshot.ch2, &snapshot.ch3, &snapshot.ch4
        };
        const CalibratedChannel calibratedChannels[4] = {
            steering, throttle, brushInput, actuatorInput
        };

        WebTelemetrySnapshot webSnapshot{};
        webSnapshot.updatedAtMs = nowMs;
        webSnapshot.calibrationReady = radioCalibration.isReady();
        webSnapshot.calibrationPendingSave = calibrationChangesPending;
        webSnapshot.centersSet = radioCalibration.hasCenters();
        webSnapshot.rangeCapturing = radioCalibration.isCapturingRange();
        webSnapshot.allChannelsValid = snapshot.allChannelsValid;
        webSnapshot.armed = globalPermit;
        webSnapshot.radioNeutral = safetyStatus.neutral;
        webSnapshot.radioSafetyState = static_cast<uint8_t>(safetyStatus.state);

        for (uint8_t i = 0; i < 4; ++i) {
            const AxisCalibration& axis = radioCalibration.getAxis(i);
            webSnapshot.axes[i].minUs = axis.minUs;
            webSnapshot.axes[i].centerUs = axis.centerUs;
            webSnapshot.axes[i].maxUs = axis.maxUs;
            webSnapshot.axes[i].deadband = axis.deadband;
            webSnapshot.axes[i].inverted = axis.inverted;

            webSnapshot.channels[i].pulseUs = rawChannels[i]->pulseUs;
            webSnapshot.channels[i].ageMs = rawChannels[i]->ageMs;
            webSnapshot.channels[i].signalValid = rawChannels[i]->valid;
            webSnapshot.channels[i].calibratedValid = calibratedChannels[i].valid;
            webSnapshot.channels[i].normalizedValue = calibratedChannels[i].valid
                ? calibratedChannels[i].value : 0.0f;
        }

        // CH7 управляет сервоприводом; здесь публикуем входную телеметрию.
        const uint16_t servoInputPulse = static_cast<uint16_t>(
            constrain(snapshot.ch7.pulseUs,
                      Config::RADIO_SPEED_LIMIT_MIN_US,
                      Config::RADIO_SPEED_LIMIT_MAX_US));
        webSnapshot.channels[4].pulseUs = snapshot.ch7.pulseUs;
        webSnapshot.channels[4].ageMs = snapshot.ch7.ageMs;
        webSnapshot.channels[4].signalValid = snapshot.ch7.valid;
        webSnapshot.channels[4].calibratedValid = snapshot.ch7.valid;
        webSnapshot.channels[4].normalizedValue = snapshot.ch7.valid
            ? static_cast<float>(servoInputPulse - Config::RADIO_SPEED_LIMIT_MIN_US) /
              static_cast<float>(Config::RADIO_SPEED_LIMIT_MAX_US - Config::RADIO_SPEED_LIMIT_MIN_US)
            : 0.0f;

        // CH8 задаёт верхний предел встроенных DAC гусениц (2,5–3,3 В).
        webSnapshot.channels[5].pulseUs = snapshot.ch8.pulseUs;
        webSnapshot.channels[5].ageMs = snapshot.ch8.ageMs;
        webSnapshot.channels[5].signalValid = snapshot.ch8.valid;
        webSnapshot.channels[5].calibratedValid = snapshot.ch8.valid;
        const float ch8MonitorScale = speedLimitScaleFromRadio(snapshot.ch8);
        webSnapshot.channels[5].normalizedValue = snapshot.ch8.valid
            ? ch8MonitorScale : 0.0f;
        webSnapshot.speedLimitPercent = static_cast<uint8_t>(
            lroundf(ch8MonitorScale * 100.0f));

        // SSR1..SSR3 показывают программные команды GPIO, не обратную связь контактов реле.
        webSnapshot.relaySsr1 = relayState.ch1Reverse;
        webSnapshot.relaySsr2 = relayState.ch2Reverse;
        webSnapshot.relaySsr3 = relayState.ch3Reverse;
        webSnapshot.relayOutputsPermitted = relayState.outputsPermitted;

        webSnapshot.outputsReady = directOutputsReady;
        webSnapshot.leftDacCode = lastLeftDacCode;
        webSnapshot.rightDacCode = lastRightDacCode;
        webSnapshot.brushOutputActive = lastBrushOutputActive;
        // Diagnostic truth from the input decoder and the physical GPIO output latch.
        webSnapshot.sbusFrameFresh = snapshot.sbusFrameFresh;
        webSnapshot.sbusFailsafe = snapshot.sbusFailsafe;
        webSnapshot.sbusFrameLost = snapshot.sbusFrameLost;
        webSnapshot.sbusPersistentFrameLoss = snapshot.sbusPersistentFrameLoss;
        webSnapshot.ch3ReceiverFailsafe = snapshot.ch3ReceiverFailsafe;
        webSnapshot.brushRadioPermitted = brushRadioPermit;
        webSnapshot.brushCommandValid = brush.valid;
        webSnapshot.brushCommandSpeed = brush.valid ? brush.speed : 0.0f;
        webSnapshot.gpio18ReadbackHigh = digitalRead(Pins::BRUSH_ENABLE) == HIGH;
        webSnapshot.servoOutputPulseUs = servoOutput.currentPulseUs();
        webSnapshot.servoRadioPermitted = servoRadioPermit;

        webServerUpdateTelemetry(webSnapshot);
    }

    // 6. Диагностика обновляется 4 раза в секунду, не блокируя цикл.
    if (nowMs - lastDiagnosticMs >= Config::SERIAL_TELEMETRY_INTERVAL_MS) {
        lastDiagnosticMs = nowMs;
        printDiagnostics(snapshot, safetyStatus, drive, relayState,
                         brush, actuator, actuatorInput);
    }

    if (radioCalibration.isCapturingRange() && nowMs - lastRangeNoticeMs >= 2000) {
        lastRangeNoticeMs = nowMs;
        terminal.println("Сбор диапазонов активен: продолжайте проходить полный ход всех каналов.");
    }

    delay(1);
}

