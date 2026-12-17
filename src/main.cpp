#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <Wire.h>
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
#include "mcp4725_dac.h"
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
TwoWire secondaryI2c(1);
bool primaryI2cInitialized = false;
bool secondaryI2cInitialized = false;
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
RelayController relayController(
    Pins::RELAY_CH1, Pins::RELAY_CH2, Pins::RELAY_CH3,
    Config::RELAY_CH1_ACTIVE_LOW, Config::RELAY_CH2_ACTIVE_LOW,
    Config::RELAY_CH3_ACTIVE_LOW,
    Config::RELAY_GPIO_OUTPUTS_ENABLED);

// I2C-0: левый DAC 0x60 и правый DAC 0x61.
// I2C-1: DAC щётки 0x61 (адрес подтверждён сканированием).
Mcp4725Dac leftTrackDac;
Mcp4725Dac rightTrackDac;
Mcp4725Dac brushDac;
bool dacDevicesReady = false;
// Состояние команды SSR4: питание MCP включено (активный LOW на GPIO23).
bool mcpPowerEnabled = false;
bool manualDacOverride = false;
bool radioDacWasEnabled = false;
uint32_t lastDacUpdateMs = 0;
uint16_t lastLeftDacCode = 0;
uint16_t lastRightDacCode = 0;
uint16_t lastBrushDacCode = 0;
uint32_t lastDiagnosticMs = 0;
uint32_t lastRangeNoticeMs = 0;
uint32_t lastWebTelemetryMs = 0;
bool calibrationChangesPending = false;
// Отдельная блокировка силовых выходов при ошибке подтверждения нуля DAC.
// Она не инвалидирует сохранённые MIN/CENTER/MAX радиоканалов.
bool outputFaultLock = false;
bool outputFaultRecoveryPending = false;
uint32_t outputFaultNeutralSinceMs = 0;
bool webServiceEnabled = false;
uint32_t systemStartupMs = 0;

// Реле канала 4 удерживает питание всех MCP4725 выключенным при старте.
// SSR4 перенесено на обычный GPIO23 (не загрузочный strapping pin).
// Для active-LOW входа рекомендуется внешняя подтяжка к 3,3 В,
// чтобы SSR оставалось выключенным, пока GPIO находится в Hi-Z при reset.
void setMcpPowerRelay(bool enabled) {
    const uint8_t activeLevel = Config::MCP_POWER_RELAY_ACTIVE_LOW ? LOW : HIGH;
    const uint8_t inactiveLevel = Config::MCP_POWER_RELAY_ACTIVE_LOW ? HIGH : LOW;
    digitalWrite(Pins::MCP_POWER_RELAY, enabled ? activeLevel : inactiveLevel);
}

// При старте SSR4 должен быть выключен: для active-LOW подаём HIGH.
void initializeMcpPowerRelay() {
    const uint8_t inactiveLevel =
        Config::MCP_POWER_RELAY_ACTIVE_LOW ? HIGH : LOW;
    digitalWrite(Pins::MCP_POWER_RELAY, inactiveLevel);
    pinMode(Pins::MCP_POWER_RELAY, OUTPUT);
}

// По истечении двух секунд включаем SSR4 и оставляем его активным.
// Эта функция намеренно не выключает SSR4 по таймеру после включения.
void enableMcpPowerAfterStartupDelay(uint32_t setupStartedAtMs) {
    const uint32_t elapsedMs = millis() - setupStartedAtMs;
    if (elapsedMs < Config::MCP_POWER_RELAY_STARTUP_DELAY_MS) {
        delay(Config::MCP_POWER_RELAY_STARTUP_DELAY_MS - elapsedMs);
    }

    setMcpPowerRelay(true); // GPIO23 LOW: SSR4 включено.
    mcpPowerEnabled = true; // Сохраняем включённое состояние на всё время работы.
    // Даём стабилизироваться питанию MCP4725 до первого обращения по I2C.
    delay(Config::MCP_POWER_SETTLE_DELAY_MS);
}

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

bool writePersistentOutputFaultLock(bool locked) {
    Preferences preferences;
    if (!preferences.begin("radioSafe", false)) {
        return false;
    }
    const bool success = preferences.putBool("outputLock", locked) > 0;
    preferences.end();
    return success;
}

bool readPersistentOutputFaultLock(bool& locked) {
    Preferences preferences;
    if (!preferences.begin("radioSafe", false)) {
        return false;
    }
    locked = preferences.getBool("outputLock", false);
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

// writeAllDacsZero объявлена заранее, так как используется в общем disarm.
bool writeAllDacsZero();

// BTS7960: RPWM/LPWM на GPIO25/26, объединённые R_EN/L_EN на GPIO27.
// 20 кГц укладываются в паспортную возможность BTS7960 (до 25 кГц).
constexpr uint32_t BTS7960_PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t BTS7960_PWM_RESOLUTION_BITS = 8;
constexpr uint8_t BTS7960_RPWM_CHANNEL = 6;
constexpr uint8_t BTS7960_LPWM_CHANNEL = 7;
constexpr uint8_t BTS7960_IO_TEST_DUTY = 64; // 25%, только при EN=LOW.
constexpr uint32_t BTS7960_IO_TEST_STEP_MS = 700;
bool btsPwmReady = false;
bool btsIoTestActive = false;
uint8_t btsIoTestStage = 0;
uint32_t btsIoTestStageStartedMs = 0;

char commandBuffer[96];
size_t commandLength = 0;

void releasePowerStagePins() {
    // Силовые выходы и управляющие входы приводятся к безопасному состоянию до запуска периферии.
    // Аппаратные цепи должны независимо обеспечивать безопасное состояние.
    // Сначала загрузить безопасный LOW, затем перевести GPIO в OUTPUT.
    // Внешние pull-down на RPWM/LPWM/EN всё равно нужны на время reset/boot.
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    pinMode(Pins::ACTUATOR_ENABLE, OUTPUT);
    digitalWrite(Pins::ACTUATOR_RPWM, LOW);
    pinMode(Pins::ACTUATOR_RPWM, OUTPUT);
    digitalWrite(Pins::ACTUATOR_LPWM, LOW);
    pinMode(Pins::ACTUATOR_LPWM, OUTPUT);
}

// Совместимая инициализация LEDC для Arduino-ESP32 2.x и 3.x.
bool beginBts7960Pwm() {
    // EN удерживается LOW до завершения всей настройки PWM.
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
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

    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    if (!btsPwmReady) {
        digitalWrite(Pins::ACTUATOR_RPWM, LOW);
        digitalWrite(Pins::ACTUATOR_LPWM, LOW);
        terminal.println("ОШИБКА: не удалось настроить PWM RPWM/LPWM BTS7960.");
        return false;
    }

    terminal.println("BTS7960 PWM GPIO25/26: 20 кГц, 8 бит; GPIO27 R_EN/L_EN удерживается LOW.");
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
    // Сначала усыпить драйвер, затем убрать PWM.
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    if (btsPwmReady) {
        writeBts7960Pwm(0, 0);
    } else {
        digitalWrite(Pins::ACTUATOR_RPWM, LOW);
        digitalWrite(Pins::ACTUATOR_LPWM, LOW);
    }
}

void startBts7960IoTest() {
    // Self-test проверяет только PWM-проводники. EN остаётся LOW,
    // поэтому силовой мост BTS7960 не должен включаться.
    if (!btsPwmReady) {
        terminal.println("BTS IO TEST невозможен: PWM GPIO25/26 не инициализирован.");
        return;
    }
    if (Config::ACTUATOR_OUTPUTS_ENABLED) {
        terminal.println("BTS IO TEST запрещён, пока включено обычное управление актуатором.");
        return;
    }

    btsIoTestActive = true;
    btsIoTestStage = 0;
    btsIoTestStageStartedMs = millis();
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    writeBts7960Pwm(BTS7960_IO_TEST_DUTY, 0);
    terminal.println("BTS IO TEST: GPIO25=20kHz/25%, GPIO26=0%; GPIO27 EN=LOW. Затем будет проверен GPIO26.");
    terminal.println("ВАЖНО: питание VS силовой части BTS7960 и мотор отключить; это тест логических сигналов.");
}

void stopBts7960IoTest() {
    btsIoTestActive = false;
    btsIoTestStage = 0;
    forceBts7960Safe();
    terminal.println("BTS IO TEST остановлен; GPIO25/26=0, GPIO27 EN=LOW.");
}

void serviceBts7960IoTest(uint32_t nowMs) {
    if (!btsIoTestActive) return;

    // На всём протяжении теста аппаратный enable удерживается выключенным.
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    if (nowMs - btsIoTestStageStartedMs < BTS7960_IO_TEST_STEP_MS) return;

    btsIoTestStageStartedMs = nowMs;
    if (btsIoTestStage == 0) {
        writeBts7960Pwm(0, BTS7960_IO_TEST_DUTY);
        btsIoTestStage = 1;
        terminal.println("BTS IO TEST: GPIO25=0%, GPIO26=20kHz/25%; GPIO27 EN=LOW.");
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

    // CH4 задаёт PWM по всей шкале 0…255. При потере общего ARM
    // или любого валидного канала силовой мост немедленно отключается.
    if (!btsPwmReady || !Config::ACTUATOR_OUTPUTS_ENABLED ||
        !Config::ACTUATOR_LIMITS_CONFIGURED || !globalPermit ||
        !allInputsValid || !command.valid ||
        (command.rpwm > 0 && command.lpwm > 0)) {
        forceBts7960Safe();
        return;
    }

    if (command.rpwm == 0 && command.lpwm == 0) {
        digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
        writeBts7960Pwm(0, 0);
        return;
    }

    writeBts7960Pwm(command.rpwm, command.lpwm);
    digitalWrite(Pins::ACTUATOR_ENABLE, HIGH);
}

// Немедленно запрещаем выходы и сбрасываем программные контуры
// перед изменением калибровки. После этого требуется новая нейтральная
// выдержка, прежде чем радиоуправление снова получит разрешение.
bool disarmForCalibrationChange() {
    // Любая операция настройки отменяет ручной DAC override и гасит все аналоговые задания.
    manualDacOverride = false;
    radioDacWasEnabled = false;

    forceBts7960Safe();
    relayController.forceInactive();
    driveController.reset();
    brushController.reset();
    actuatorController.reset();
    radioSafety.reset();

    if (!writeAllDacsZero()) {
        // Если ноль не подтверждён, запрещаем повторный ARM до новой полной калибровки.
        dacDevicesReady = false;
        calibrationChangesPending = true;
        if (!writePersistentCalibrationLock(true)) {
            terminal.println("ПРЕДУПРЕЖДЕНИЕ: не удалось записать блокировку DAC в NVS.");
        }
        radioCalibration.invalidate();
        terminal.println("ОШИБКА: DAC не подтвердили ноль. Радиоуправление заблокировано; проверьте I2C/DAC.");
        return false;
    }
    return true;
}

// Отдельная безопасная процедура для изменения Deadband/инверсии.
// При ошибке DAC сохраняет профиль radioCal, но блокирует все силовые выходы
// через отдельный outputLock до успешной проверки всех DAC при следующем старте.
bool disarmForAxisParameterChange() {
    manualDacOverride = false;
    radioDacWasEnabled = false;

    forceBts7960Safe();
    relayController.forceInactive();
    driveController.reset();
    brushController.reset();
    actuatorController.reset();
    radioSafety.reset();

    if (!writeAllDacsZero()) {
        dacDevicesReady = false;
        outputFaultLock = true;
        if (!writePersistentOutputFaultLock(true)) {
            terminal.println("ОШИБКА: не удалось сохранить блокировку силовых выходов в NVS.");
        }
        terminal.println("ОШИБКА: DAC не подтвердили ноль. Калибровка сохранена без изменений, все силовые выходы заблокированы.");
        return false;
    }
    return true;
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

    // Перед измерением снимаем ARM и записываем ноль во все три DAC.
    // При ошибке измерения старый профиль не уничтожается: постоянная
    // блокировка и новая калибровка начинаются только после успешного замера.
    if (!disarmForCalibrationChange()) {
        return fail("Измерение не начато: DAC не подтвердили ноль. Проверьте I2C и питание MCP4725.");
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


bool initializeI2cBuses() {
    if (!primaryI2cInitialized) {
        primaryI2cInitialized =
            Wire.begin(Pins::I2C0_SDA, Pins::I2C0_SCL, 100000);
        if (!primaryI2cInitialized) {
            terminal.println("ОШИБКА запуска I2C0 (GPIO21/22).");
        }
    }

    if (!secondaryI2cInitialized) {
        secondaryI2cInitialized =
            secondaryI2c.begin(Pins::I2C1_SDA, Pins::I2C1_SCL, 100000);
        if (!secondaryI2cInitialized) {
            terminal.println("ОШИБКА запуска I2C1 (GPIO18/19).");
        }
    }

    // Шины независимы: неисправность одной не должна мешать проверке другой.
    return primaryI2cInitialized || secondaryI2cInitialized;
}

bool initializeDacDevices() {
    if (!initializeI2cBuses()) {
        terminal.println("ОШИБКА: обе I2C-шины недоступны.");
        return false;
    }

    const bool leftFound = primaryI2cInitialized && leftTrackDac.begin(Wire, 0x60);
    const bool rightFound = primaryI2cInitialized && rightTrackDac.begin(Wire, 0x61);
    const bool brushFound = secondaryI2cInitialized && brushDac.begin(secondaryI2c, 0x61);

    terminal.print("MCP4725 LEFT I2C0/0x60: ");
    terminal.println(leftFound ? "FOUND" : "NOT FOUND");
    terminal.print("MCP4725 RIGHT I2C0/0x61: ");
    terminal.println(rightFound ? "FOUND" : "NOT FOUND");
    terminal.print("MCP4725 BRUSH I2C1/0x61: ");
    terminal.println(brushFound ? "FOUND" : "NOT FOUND");

    return leftFound && rightFound && brushFound;
}

uint16_t speedToDacCode(float speed) {
    if (!isfinite(speed)) {
        return 0;
    }
    const float magnitude = constrain(fabsf(speed), 0.0f, 1.0f);
    return static_cast<uint16_t>(lroundf(magnitude * 4095.0f));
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

uint16_t dacMaxCodeFromRadio(const RadioChannelReading& channel) {
    const float knob = channel.valid ? speedLimitScaleFromRadio(channel) : 0.0f;
    // MCP4725 VOUT is proportional to VDD; this assumes the configured VDD.
    const float maxVoltage = Config::TRACK_DAC_MAX_VOLTAGE_MIN + knob *
        (Config::TRACK_DAC_MAX_VOLTAGE_MAX - Config::TRACK_DAC_MAX_VOLTAGE_MIN);
    return static_cast<uint16_t>(lroundf(
        (maxVoltage / Config::MCP4725_VDD_VOLTS) * 4095.0f));
}

uint16_t trackSpeedToDacCode(float speed, uint16_t maxCode) {
    if (!isfinite(speed)) {
        return 0;
    }

    const float magnitude = constrain(fabsf(speed), 0.0f, 1.0f);
    const float threshold = Config::RELAY_CHANNEL_REVERSE_THRESHOLD;
    if (magnitude <= threshold) {
        return 0;
    }

    // Плавно масштабируем оставшийся диапазон 0..1 после порога.
    const float effectiveSpeed = (magnitude - threshold) / (1.0f - threshold);
    return static_cast<uint16_t>(lroundf(effectiveSpeed * maxCode));
}

bool writeAllDacsZero() {
    const bool leftOk = leftTrackDac.writeRaw(0);
    const bool rightOk = rightTrackDac.writeRaw(0);
    const bool brushOk = brushDac.writeRaw(0);
    lastLeftDacCode = 0;
    lastRightDacCode = 0;
    lastBrushDacCode = 0;
    return leftOk && rightOk && brushOk;
}

bool updateRadioDacOutputs(const DriveCommand& drive,
                           const BrushCommand& brush,
                           const RadioChannelReading& ch8,
                           bool permitted,
                           bool brushPermitted,
                           bool sbusLinkValid,
                           uint32_t nowMs) {
    // Потеря SBUS отменяет ручной режим и сбрасывает все три DAC.
    if (!sbusLinkValid && manualDacOverride) {
        manualDacOverride = false;
        radioDacWasEnabled = false;
        if (dacDevicesReady && !writeAllDacsZero()) {
            dacDevicesReady = false;
            outputFaultLock = true;
            writePersistentOutputFaultLock(true);
            terminal.println("ОШИБКА: не удалось обнулить все DAC при потере SBUS; выходы заблокированы.");
            return false;
        }
    }

    // Ручные команды dac ... удерживают выбранные тестовые уровни,
    // пока оператор явно не отправит "dac auto".
    if (manualDacOverride) {
        return true;
    }

    if (!permitted || !dacDevicesReady) {
        // При первой блокировке после активного управления немедленно
        // сбросить все три аналоговых задания в ноль.
        if (radioDacWasEnabled) {
            if (!writeAllDacsZero()) {
                dacDevicesReady = false;
                outputFaultLock = true;
                writePersistentOutputFaultLock(true);
                terminal.println("ОШИБКА: не удалось сбросить DAC при снятии разрешения; выходы заблокированы.");
            }
            radioDacWasEnabled = false;
        }
        return dacDevicesReady;
    }

    // Ограничиваем частоту I2C-записей, чтобы не перегружать шины.
    if (nowMs - lastDacUpdateMs < Config::DAC_UPDATE_INTERVAL_MS) {
        return true;
    }
    lastDacUpdateMs = nowMs;

    // CH8 задаёт верхний предел только тяговых DAC. Если SBUS недоступен,
    // используется минимальная уставка 2,5 В, а управление не блокируется.
    const uint16_t maxCode = dacMaxCodeFromRadio(ch8);
    const uint16_t leftCode = trackSpeedToDacCode(drive.left, maxCode);
    const uint16_t rightCode = trackSpeedToDacCode(drive.right, maxCode);
    const uint16_t brushCode = brushPermitted
        ? speedToDacCode(brush.speed)
        : 0;

    const bool leftOk = leftTrackDac.writeRaw(leftCode);
    const bool rightOk = rightTrackDac.writeRaw(rightCode);
    const bool brushOk = brushDac.writeRaw(brushCode);

    if (!leftOk || !rightOk || !brushOk) {
        // При ошибке любой шины исключаем неполное/несогласованное управление.
        const bool allZeroed = writeAllDacsZero();
        dacDevicesReady = false;
        radioDacWasEnabled = false;
        outputFaultLock = true;
        writePersistentOutputFaultLock(true);
        terminal.println("ОШИБКА записи DAC: все аналоговые задания сброшены; проверьте I2C.");
        if (!allZeroed) {
            terminal.println("ОШИБКА: нулевые значения не подтверждены; проверьте силовой E-stop.");
        }
        return false;
    }

    lastLeftDacCode = leftCode;
    lastRightDacCode = rightCode;
    lastBrushDacCode = brushCode;
    radioDacWasEnabled = true;
    return true;
}

bool writeDacCode(Mcp4725Dac& dac, const char* name, uint16_t code) {
    const bool ok = dac.writeRaw(code);
    terminal.print("DAC ");
    terminal.print(name);
    terminal.print(" code=");
    terminal.print(code);
    terminal.print("/4095 (");
    terminal.print((static_cast<float>(code) * 100.0f) / 4095.0f, 1);
    terminal.print("%): ");
    terminal.println(ok ? "WRITE OK" : "WRITE FAILED - check I2C/address/power");
    return ok;
}

void zeroAllDacsAtStartup() {
    dacDevicesReady = initializeDacDevices();

    // Нулевой код записывается только в volatile DAC register.
    // EEPROM модуля не перезаписывается.
    const bool leftZero = leftTrackDac.writeRaw(0);
    const bool rightZero = rightTrackDac.writeRaw(0);
    const bool brushZero = brushDac.writeRaw(0);
    dacDevicesReady = dacDevicesReady && leftZero && rightZero && brushZero;

    terminal.println("MCP4725 startup zero:");
    terminal.print("  LEFT: "); terminal.println(leftZero ? "OK" : "NO ACK");
    terminal.print("  RIGHT: "); terminal.println(rightZero ? "OK" : "NO ACK");
    terminal.print("  BRUSH: "); terminal.println(brushZero ? "OK" : "NO ACK");
}

void printDacStatus() {
    terminal.println("MCP4725 status (I2C ACK only; safe-zero readiness is tracked separately):");
    const bool leftAck = leftTrackDac.probe();
    const bool rightAck = rightTrackDac.probe();
    const bool brushAck = brushDac.probe();

    terminal.print("  LEFT  I2C0 GPIO21/22 addr=0x60: ");
    terminal.println(leftAck ? "ACK" : "NO ACK");
    terminal.print("  RIGHT I2C0 GPIO21/22 addr=0x61: ");
    terminal.println(rightAck ? "ACK" : "NO ACK");
    terminal.print("  BRUSH I2C1 GPIO18/19 addr=0x61: ");
    terminal.println(brushAck ? "ACK" : "NO ACK");

    // Повторный ACK при probe() не подтверждает запись нулевого DAC-кода.
    // Команда диагностики не должна снимать блокировку после ошибки записи.
    if (!leftAck || !rightAck || !brushAck) {
        dacDevicesReady = false;
    }
    terminal.print("  CONTROL READY (all DAC zero confirmed): ");
    terminal.println(dacDevicesReady ? "YES" : "NO — use 'dac auto' to reinitialize and zero all DACs");
}

bool writeNamedDac(const char* name, uint16_t code) {
    if (strcmp(name, "left") == 0) {
        return writeDacCode(leftTrackDac, "LEFT", code);
    }
    if (strcmp(name, "right") == 0) {
        return writeDacCode(rightTrackDac, "RIGHT", code);
    }
    if (strcmp(name, "brush") == 0) {
        return writeDacCode(brushDac, "BRUSH", code);
    }
    terminal.println("Неизвестный DAC. Используйте left, right или brush.");
    return false;
}

void scanI2cBus(TwoWire& bus, const char* busName) {
    terminal.print("I2C ");
    terminal.print(busName);
    terminal.println(" scan:");

    uint8_t found = 0;
    for (uint8_t address = 0x03; address <= 0x77; ++address) {
        bus.beginTransmission(address);
        const uint8_t error = bus.endTransmission();
        if (error == 0) {
            terminal.print("  найден адрес 0x");
            if (address < 0x10) terminal.print('0');
            terminal.println(address, HEX);
            ++found;
        }
    }

    if (found == 0) {
        terminal.println("  устройства не обнаружены");
    }
}

void scanI2cBuses() {
    // Поиск адресов не записывает значения в DAC.
    initializeI2cBuses();

    if (primaryI2cInitialized) {
        scanI2cBus(Wire, "0 (GPIO21/22)");
    }
    if (secondaryI2cInitialized) {
        scanI2cBus(secondaryI2c, "1 (GPIO18/19)");
    }

    terminal.println("Сканирование завершено. Запись в DAC не выполнялась.");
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
    terminal.println("  i2c scan                     - поиск I2C-адресов (без записи в DAC)");
    terminal.println("  dac status                   - проверить три MCP4725");
    terminal.println("  dac zero                     - записать ноль во все три DAC");
    terminal.println("  dac left <0-4095>            - задать тестовый код левого DAC");
    terminal.println("  dac right <0-4095>           - задать тестовый код правого DAC");
    terminal.println("  dac brush <0-4095>           - задать тестовый код DAC щётки");
    terminal.println("  dac all <0-4095>             - задать одинаковый тестовый код всем DAC");
    terminal.println("  dac auto                     - вернуть автоматическое управление от CH1-CH3");
    terminal.println("  bts io test                  - проверить PWM GPIO25/26 при GPIO27 EN=LOW");
    terminal.println("  bts io stop                  - остановить тест BTS7960 и установить безопасные уровни");
    terminal.println("ТЕСТ DAC: моторные контроллеры и двигатели должны быть физически отключены.");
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

    if (command == "i2c scan") {
        // Сканирование может занять время: на время команды снять ARM
        // и принудительно выключить доступные релейные выходы.
        disarmForCalibrationChange();
        scanI2cBuses();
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

    if (command.startsWith("dac ")) {
        if (command == "dac status") {
            initializeDacDevices();
            printDacStatus();
            return;
        }

        if (command == "dac auto") {
            // Сначала отключаем все приводы и только затем снимаем ручной override.
            forceBts7960Safe();
            relayController.forceInactive();
            driveController.reset();
            brushController.reset();
            actuatorController.reset();
            radioSafety.reset();

            const bool initialized = initializeDacDevices();
            const bool allZeroed = writeAllDacsZero();
            dacDevicesReady = initialized && allZeroed;
            if (dacDevicesReady) {
                manualDacOverride = false;
                radioDacWasEnabled = false;
                radioSafety.reset();
                if (outputFaultLock) {
                    outputFaultRecoveryPending = true;
                    outputFaultNeutralSinceMs = 0;
                }
                terminal.println("Автоматический режим DAC включён. Повторное разрешение только после нейтрали 250 мс.");
            } else {
                manualDacOverride = true;
                calibrationChangesPending = true;
                writePersistentCalibrationLock(true);
                radioCalibration.invalidate();
                terminal.println("Автоматический режим не включён: DAC не подтвердили ноль; все выходы остаются заблокированы.");
            }
            return;
        }

        // DAC-команды переведены в ручной тестовый режим.
        // Сначала снять радиоуправление и обнулить все каналы, затем задать тестовый код.
        if (!disarmForCalibrationChange()) {
            terminal.println("Тест DAC запрещён: не удалось подтвердить нулевые значения всех каналов.");
            return;
        }
        manualDacOverride = true;
        const bool initialized = initializeDacDevices();
        const bool allZeroed = writeAllDacsZero();
        dacDevicesReady = initialized && allZeroed;
        if (!dacDevicesReady) {
            // Не отпускать глобальную блокировку при неполной инициализации или ошибке нуля.
            calibrationChangesPending = true;
            writePersistentCalibrationLock(true);
            radioCalibration.invalidate();
            terminal.println("Тест DAC остановлен: DAC не подтвердили ноль; все выходы остаются заблокированы.");
            return;
        }

        if (command == "dac zero") {
            const bool ok = writeAllDacsZero();
            terminal.println(ok ? "Все DAC установлены в ноль; ручной режим активен."
                              : "Ошибка записи нуля в один или несколько DAC.");
            return;
        }

        char dacName[12] = {0};
        int requestedCode = -1;
        if (sscanf(command.c_str(), "dac %11s %d", dacName, &requestedCode) == 2) {
            if (requestedCode < 0 || requestedCode > 4095) {
                terminal.println("Код DAC должен быть в диапазоне 0..4095.");
                return;
            }

            const uint16_t code = static_cast<uint16_t>(requestedCode);
            if (strcmp(dacName, "all") == 0) {
                const bool leftOk = writeDacCode(leftTrackDac, "LEFT", code);
                const bool rightOk = writeDacCode(rightTrackDac, "RIGHT", code);
                const bool brushOk = writeDacCode(brushDac, "BRUSH", code);
                terminal.println((leftOk && rightOk && brushOk)
                                   ? "Все три DAC записаны; ручной режим активен."
                                   : "Не все DAC подтвердили запись; проверьте I2C.");
            } else {
                writeNamedDac(dacName, code);
            }
            return;
        }

        terminal.println("Команды: dac status | dac zero | dac auto | dac left/right/brush <0..4095> | dac all <0..4095>");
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
    const uint32_t setupStartedAtMs = systemStartupMs;

    // Полностью отключаем сообщения ESP-IDF; текстовый вывод приложения
    // дополнительно подавляется через TerminalOutputDisabled.
    esp_log_level_set("*", ESP_LOG_NONE);

    initializeMcpPowerRelay();
    releasePowerStagePins();

    // Сразу после безопасной настройки выводов актуатора перевести SSR в OFF.
    // При active-LOW сначала выставляется HIGH, затем GPIO становится OUTPUT.
    // Это должно произойти до любой задержки на проверку сервисной перемычки.
    relayController.begin();

    // SSR4 / GPIO23: удерживаем HIGH (OFF) с начала setup();
    // через 2 секунды от запуска платы переключаем GPIO23 в LOW (ON).
    // После включения SSR4 остаётся активным постоянно.
    enableMcpPowerAfterStartupDelay(setupStartedAtMs);

    const bool serviceWifiJumperInstalled = readServiceWifiJumperAtStartup();

    terminal.begin(Config::SERIAL_BAUD);
    delay(150);
    beginBts7960Pwm();
    radioInput.begin();
    servoOutput.begin();

    // SSR4 уже включено по стартовому таймеру; инициализируем I2C и DAC.
    zeroAllDacsAtStartup();

    bool persistentOutputLock = false;
    const bool outputLockRead = readPersistentOutputFaultLock(persistentOutputLock);
    if (!outputLockRead) {
        outputFaultLock = true;
        writePersistentOutputFaultLock(true);
        terminal.println("ОШИБКА чтения блокировки DAC из NVS. Силовые выходы заблокированы.");
    } else if (persistentOutputLock) {
        // Даже после восстановления DAC сначала требуем устойчивую нейтраль
        // всех каналов, прежде чем снять аппаратно-программную блокировку.
        outputFaultLock = true;
        outputFaultRecoveryPending = dacDevicesReady;
        terminal.println(dacDevicesReady
            ? "DAC исправны. Для снятия блокировки удерживайте все органы управления в нейтрали 250 мс."
            : "Силовые выходы заблокированы: DAC не подтвердили готовность и нулевые записи. Устраните ошибку и перезапустите ESP32.");
    }

    bool persistentCalibrationLock = false;
    const bool persistentLockRead = readPersistentCalibrationLock(persistentCalibrationLock);
    if (!persistentLockRead || persistentCalibrationLock) {
        calibrationChangesPending = true;
        radioCalibration.invalidate();
        if (!persistentLockRead) {
            writePersistentCalibrationLock(true);
            terminal.println("ОШИБКА чтения статуса калибровки в NVS. Работа заблокирована по безопасному режиму.");
        } else {
            terminal.println("Незавершённая калибровка обнаружена после перезапуска. Старый профиль не активирован.");
        }
    } else if (radioCalibration.load()) {
        terminal.println("Сохранённая калибровка загружена из NVS.");
    } else {
        terminal.println("Калибровка не найдена или недействительна. Каналы отображаются как UNCAL.");
    }

    terminal.println();
    terminal.println("Гусеничная платформа: калибровка радиоуправления MC8RE-V2");
    terminal.println("Входы радио: logical CH1 <- GPIO35 (physical CH2), logical CH2 <- GPIO34 (physical CH1).");
    terminal.println("Назначение: CH1 -> STEERING | CH2 -> THROTTLE | CH3 -> BRUSH | CH4 -> ACTUATOR.");
    terminal.println("CH3 brush switch: negative / neutral / positive; neutral band +/-25%.");
    terminal.println("Нормализованные значения доступны только после успешной калибровки.");
    terminal.println("SSR1->LEFT_TRACK GPIO16 | SSR2->RIGHT_TRACK GPIO17 | SSR3->BRUSH GPIO13 | SSR4_MCP_POWER GPIO23 active-LOW (OFF=HIGH, ON=LOW after 2s).");
    terminal.println(Config::RELAY_GPIO_OUTPUTS_ENABLED
                       ? "SSR GPIO outputs ENABLED (bench): GPIO16/17/13."
                       : "SSR GPIO outputs DISABLED: pins remain INPUT.");
    terminal.println(Config::BENCH_TEST_MODE
                       ? "BENCH MODE: SSR1-SSR3 enabled; BTS7960 EN remains LOW unless safety gates are opened."
                       : "NORMAL MODE: SSR4 supplies MCP on GPIO23 after startup delay; BTS7960 remains protected by actuator safety gates.");
    terminal.println("MCP4725 connected: I2C0 0x60 LEFT, 0x61 RIGHT; I2C1 0x61 BRUSH.");
    terminal.println("IMPORTANT: with MCP4725 VCC=5V, use bidirectional I2C level shifter: ESP32 side 3.3V.");
    terminal.println("Never connect 5V-pulled SDA/SCL directly to ESP32 GPIO.");
    terminal.println("Radio-to-DAC control: CH1/CH2 -> Tank Mixing -> LEFT/RIGHT DAC; CH3 -> BRUSH DAC.");
    terminal.println("BTS7960: RPWM=GPIO25, LPWM=GPIO26, R_EN+L_EN=GPIO27.");
    terminal.println(Config::ACTUATOR_OUTPUTS_ENABLED && Config::ACTUATOR_LIMITS_CONFIGURED
                       ? "BTS7960 CH4 radio control ENABLED: full proportional PWM range."
                       : "BTS7960 actuator output DISABLED by configuration.");
    terminal.println("Старт: ARM после валидных PWM CH1-CH4, отсутствия SBUS failsafe и нейтрали 250 мс. CH4 актуатора дополнительно заблокирован первые 2 с.");
    terminal.println("После потери сигнала/изменения калибровки повторный ARM только после нейтрали 250 мс.");
    terminal.println("SSR polarity: ACTIVE LOW (bench assumption); idle=HIGH, active=LOW.");
    terminal.println("Перед движением стиков проверьте, что при старте все SSR не активны.");
    terminal.println("Команда i2c scan ищет I2C-адреса, не записывая данные в DAC.");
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
    terminal.print(" SSR4_MCP_POWER_GPIO23=");
    terminal.println(mcpPowerEnabled ? "ACTIVE_LOW" : "INACTIVE_HIGH");
    terminal.print("DAC_CODES LEFT=");
    terminal.print(lastLeftDacCode);
    terminal.print(" RIGHT=");
    terminal.print(lastRightDacCode);
    terminal.print(" BRUSH=");
    terminal.print(lastBrushDacCode);
    terminal.print(" MODE=");
    terminal.println(manualDacOverride ? "MANUAL" : (dacDevicesReady ? "RADIO/AUTO" : "DAC_FAULT"));

    terminal.print("BRUSH ");
    if (brush.valid) {
        terminal.print("DAC_CMD=");
        terminal.print(brush.speed, 3);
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
            if (outputFaultLock) {
                message = "Выходы заблокированы из-за ошибки DAC. Проверьте I2C.";
                break;
            }
            if (!disarmForAxisParameterChange()) {
                message = "Ошибка DAC. Калибровка сохранена, выходы заблокированы.";
                break;
            }
            if (!markCalibrationChangesPending()) {
                message = "Ошибка записи блокировки NVS; параметры не менялись.";
                break;
            }

            const uint8_t channelIndex = static_cast<uint8_t>(command.channel - 1U);
            const AxisCalibration previousAxis = radioCalibration.getAxis(channelIndex);
            const bool deadbandApplied = radioCalibration.setDeadband(channelIndex, command.deadband);
            const bool inversionApplied = deadbandApplied &&
                radioCalibration.setInverted(channelIndex, command.inverted);

            if (!deadbandApplied || !inversionApplied) {
                // Откатываем только выбранный канал; остальные три оси не трогаем.
                radioCalibration.setDeadband(channelIndex, previousAxis.deadband);
                radioCalibration.setInverted(channelIndex, previousAxis.inverted);
                if (radioCalibration.save() && clearCalibrationChangesPending()) {
                    message = "Недопустимые настройки. Прежние параметры канала восстановлены и сохранены; остальные каналы не изменены.";
                } else {
                    message = "Ошибка NVS. Повторите сохранение, питание не выключайте.";
                }
                break;
            }

            // Сохраняем полный профиль: изменились только параметры выбранного канала,
            // MIN/CENTER/MAX и все параметры остальных трёх каналов остаются прежними.
            if (!radioCalibration.save()) {
                message = "Ошибка NVS. Повторите сохранение, питание не выключайте.";
                break;
            }
            if (!clearCalibrationChangesPending()) {
                message = "Профиль записан; повторите сохранение для снятия блокировки.";
                break;
            }

            success = true;
            message = "Настройки сохранены; остальные каналы не изменены.";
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

    // 1. Обслужить команды пользователя и получить свежие PWM-импульсы.
    pollSerialCommands();
    const RadioSnapshot snapshot = radioInput.read();
    // CH7 PWM на GPIO36 управляет сервоприводом независимо от ARM гусениц.
    // При потере/некорректном импульсе ServoOutput возвращает его в центр.
    servoOutput.update(snapshot.ch7, true);
    radioCalibration.updateRangeCapture(snapshot);

    // 2. Перевести логические CH1/CH2 в команды [-1; +1].
    // Перестановка физических GPIO выполнена на уровне RadioInput в pins.h:
    // logical CH1 reads GPIO35; logical CH2 reads GPIO34.
    const CalibratedChannel steering = radioCalibration.normalize(0, snapshot.ch1);
    const CalibratedChannel throttle = radioCalibration.normalize(1, snapshot.ch2);
    const CalibratedChannel brushInput = radioCalibration.normalize(2, snapshot.ch3);
    const CalibratedChannel actuatorInput = radioCalibration.normalize(3, snapshot.ch4);

    const uint32_t nowMs = millis();
    const bool allCalibratedInputsValid =
        snapshot.allChannelsValid &&
        steering.valid && throttle.valid && brushInput.valid && actuatorInput.valid;
    // PWM приёмника может оставаться правдоподобным после потери RF-связи.
    // Требуем свежий SBUS CH8 без failsafe, чтобы fail-safe PWM CH3 не включил щётку.
    const bool sbusLinkValid = snapshot.ch8.valid && !snapshot.sbusFailsafe;

    // 3. Общее разрешение: валидны все каналы и все органы управления
    // удерживаются в нейтрали заданное время после включения/потери сигнала.
    const RadioSafetyStatus safetyStatus = radioSafety.update(
        steering.value, throttle.value, brushInput.value, actuatorInput.value,
        allCalibratedInputsValid && sbusLinkValid,
        radioCalibration.isReady(), nowMs);

    if (outputFaultRecoveryPending) {
        if (dacDevicesReady && allCalibratedInputsValid && safetyStatus.neutral) {
            if (outputFaultNeutralSinceMs == 0) {
                outputFaultNeutralSinceMs = nowMs;
            } else if (nowMs - outputFaultNeutralSinceMs >= Config::RADIO_ARM_NEUTRAL_HOLD_MS) {
                if (writePersistentOutputFaultLock(false)) {
                    outputFaultLock = false;
                    outputFaultRecoveryPending = false;
                    terminal.println("Устойчивая нейтраль подтверждена. Блокировка силовых выходов снята.");
                } else {
                    outputFaultRecoveryPending = false;
                    terminal.println("ОШИБКА NVS: не удалось снять блокировку DAC. Перезапустите ESP32 после проверки памяти.");
                }
            }
        } else {
            outputFaultNeutralSinceMs = 0;
        }
    }

    const bool globalPermit =
        safetyStatus.armed && !calibrationChangesPending &&
        !manualDacOverride && !outputFaultLock && dacDevicesReady;

    // 4. Рассчитать команды гусениц, щётки и актуатора. Физические DAC
    // управляются от радио только при валидных входах и разрешении безопасности.
    const DriveCommand drive = driveController.update(
        throttle.value, steering.value, nowMs,
        allCalibratedInputsValid && globalPermit);
    const BrushCommand brush = brushController.update(
        brushInput.value, nowMs,
        allCalibratedInputsValid && globalPermit && sbusLinkValid);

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
    const bool dacOutputsHealthy =
        updateRadioDacOutputs(drive, brush, snapshot.ch8, radioDacPermit,
                              brush.valid, sbusLinkValid, nowMs);

    // В стендовом режиме проверка SSR не должна зависеть от наличия всех трёх DAC:
    // это позволяет отдельно проверить релейную плату. Глобальная радиоблокировка
    // и проверка валидности всех каналов остаются обязательными.
    // В рабочем режиме исправность DAC по-прежнему является обязательным условием.
    const bool relayPermit = relayControlPermit(
        globalPermit, dacOutputsHealthy, Config::BENCH_TEST_MODE);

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
    if (webServiceEnabled && nowMs - lastWebTelemetryMs >= 50U) {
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
        webSnapshot.manualDacOverride = manualDacOverride;
        webSnapshot.outputFaultLock = outputFaultLock;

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

        // CH8 задаёт максимальный выход двух тяговых MCP4725 (2,5..5 В при VDD=5 В).
        webSnapshot.channels[5].pulseUs = snapshot.ch8.pulseUs;
        webSnapshot.channels[5].ageMs = snapshot.ch8.ageMs;
        webSnapshot.channels[5].signalValid = snapshot.ch8.valid;
        webSnapshot.channels[5].calibratedValid = snapshot.ch8.valid;
        const float ch8MonitorScale = speedLimitScaleFromRadio(snapshot.ch8);
        webSnapshot.channels[5].normalizedValue = snapshot.ch8.valid
            ? ch8MonitorScale : 0.0f;
        webSnapshot.speedLimitPercent = static_cast<uint8_t>(
            lroundf(ch8MonitorScale * 100.0f));

        webSnapshot.mcpPowerEnabled = mcpPowerEnabled;

        // SSR1..SSR3 показывают программные команды GPIO, не обратную связь контактов реле.
        webSnapshot.relaySsr1 = relayState.ch1Reverse;
        webSnapshot.relaySsr2 = relayState.ch2Reverse;
        webSnapshot.relaySsr3 = relayState.ch3Reverse;
        webSnapshot.relayOutputsPermitted = relayState.outputsPermitted;

        webSnapshot.dacLeftReady = leftTrackDac.isReady();
        webSnapshot.dacRightReady = rightTrackDac.isReady();
        webSnapshot.dacBrushReady = brushDac.isReady();
        webSnapshot.leftDacCode = lastLeftDacCode;
        webSnapshot.rightDacCode = lastRightDacCode;
        webSnapshot.brushDacCode = lastBrushDacCode;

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
