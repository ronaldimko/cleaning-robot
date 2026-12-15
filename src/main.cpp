#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <Wire.h>
#include <Preferences.h>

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
#include "web_server.h"

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

namespace {
RadioInput radioInput;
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
        Serial.println("ОШИБКА: не удалось сохранить блокировку калибровки в NVS. Операция отменена.");
        return false;
    }
    return true;
}

bool clearCalibrationChangesPending() {
    if (!writePersistentCalibrationLock(false)) {
        calibrationChangesPending = true;
        Serial.println("ОШИБКА: новый профиль записан, но не удалось снять блокировку NVS. Повторите сохранение.");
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
    // SSR4 исключён из логики: фиксируем его вход в неактивном HIGH.
    digitalWrite(Pins::SSR4_UNUSED, HIGH);
    pinMode(Pins::SSR4_UNUSED, OUTPUT);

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
        Serial.println("ОШИБКА: не удалось настроить PWM RPWM/LPWM BTS7960.");
        return false;
    }

    Serial.println("BTS7960 PWM GPIO25/26: 20 кГц, 8 бит; GPIO27 R_EN/L_EN удерживается LOW.");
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
        Serial.println("BTS IO TEST невозможен: PWM GPIO25/26 не инициализирован.");
        return;
    }
    if (Config::ACTUATOR_OUTPUTS_ENABLED) {
        Serial.println("BTS IO TEST запрещён, пока включено обычное управление актуатором.");
        return;
    }

    btsIoTestActive = true;
    btsIoTestStage = 0;
    btsIoTestStageStartedMs = millis();
    digitalWrite(Pins::ACTUATOR_ENABLE, LOW);
    writeBts7960Pwm(BTS7960_IO_TEST_DUTY, 0);
    Serial.println("BTS IO TEST: GPIO25=20kHz/25%, GPIO26=0%; GPIO27 EN=LOW. Затем будет проверен GPIO26.");
    Serial.println("ВАЖНО: питание VS силовой части BTS7960 и мотор отключить; это тест логических сигналов.");
}

void stopBts7960IoTest() {
    btsIoTestActive = false;
    btsIoTestStage = 0;
    forceBts7960Safe();
    Serial.println("BTS IO TEST остановлен; GPIO25/26=0, GPIO27 EN=LOW.");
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
        Serial.println("BTS IO TEST: GPIO25=0%, GPIO26=20kHz/25%; GPIO27 EN=LOW.");
        return;
    }

    stopBts7960IoTest();
    Serial.println("BTS IO TEST завершён. Проверены оба PWM-сигнала; силовой мост не разрешался.");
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
            Serial.println("ПРЕДУПРЕЖДЕНИЕ: не удалось записать блокировку DAC в NVS.");
        }
        radioCalibration.invalidate();
        Serial.println("ОШИБКА: DAC не подтвердили ноль. Радиоуправление заблокировано; проверьте I2C/DAC.");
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
            Serial.println("ОШИБКА: не удалось сохранить блокировку силовых выходов в NVS.");
        }
        Serial.println("ОШИБКА: DAC не подтвердили ноль. Калибровка сохранена без изменений, все силовые выходы заблокированы.");
        return false;
    }
    return true;
}

const RadioChannelReading& channelAt(const RadioSnapshot& snapshot, uint8_t index) {
    switch (index) {
        case 0: return snapshot.ch1;
        case 1: return snapshot.ch2;
        case 2: return snapshot.ch3;
        default: return snapshot.ch4;
    }
}

void printChannel(const char* name,
                  uint8_t index,
                  const RadioChannelReading& channel) {
    Serial.print(name);
    Serial.print('=');

    if (!channel.valid) {
        Serial.print("INVALID");
        if (channel.pulseUs != 0) {
            Serial.print(" last=");
            Serial.print(channel.pulseUs);
            Serial.print("us age=");
            Serial.print(channel.ageMs);
            Serial.print("ms");
        }
        return;
    }

    Serial.print(channel.pulseUs);
    Serial.print("us");

    if (radioCalibration.isReady()) {
        const CalibratedChannel calibrated = radioCalibration.normalize(index, channel);
        Serial.print(" [");
        if (calibrated.valid) {
            Serial.print(calibrated.value, 3);
        } else {
            Serial.print("INVALID");
        }
        Serial.print(']');
    } else {
        Serial.print(" [UNCAL]");
    }
}

bool captureNeutralCenters() {
    // Команда блокирующая (до 2 секунд): снять ARM, сбросить DAC и инвалидировать старый профиль.
    if (!disarmForCalibrationChange()) {
        return false;
    }
    if (!markCalibrationChangesPending()) {
        return false;
    }
    radioCalibration.invalidate();

    constexpr uint32_t SAMPLE_INTERVAL_MS = 20;

    uint32_t sums[4] = {0, 0, 0, 0};
    uint16_t minimums[4] = {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
    uint16_t maximums[4] = {0, 0, 0, 0};
    uint16_t samples = 0;

    Serial.println("Калибровка нейтрали: не трогайте органы управления...");
    const uint32_t startMs = millis();

    while (millis() - startMs < Config::RADIO_CENTER_CAPTURE_MS) {
        const RadioSnapshot snapshot = radioInput.read();
        if (!snapshot.allChannelsValid) {
            Serial.println("ОШИБКА: нет корректного PWM на всех четырёх каналах. Центр не записан.");
            return false;
        }

        for (uint8_t i = 0; i < 4; ++i) {
            const uint16_t value = channelAt(snapshot, i).pulseUs;
            sums[i] += value;
            if (value < minimums[i]) minimums[i] = value;
            if (value > maximums[i]) maximums[i] = value;
        }

        ++samples;
        delay(SAMPLE_INTERVAL_MS);
    }

    if (samples < 50) {
        Serial.println("ОШИБКА: недостаточно измерений для определения нейтрали.");
        return false;
    }

    uint16_t centers[4];
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t jitter = maximums[i] - minimums[i];
        if (jitter > Config::RADIO_CENTER_MAX_JITTER_US) {
            Serial.print("ОШИБКА: CH");
            Serial.print(i + 1);
            Serial.print(" нестабилен в нейтрали, разброс ");
            Serial.print(jitter);
            Serial.println(" мкс. Повторите при неподвижных органах управления.");
            return false;
        }
        centers[i] = static_cast<uint16_t>((sums[i] + samples / 2U) / samples);
    }

    if (!radioCalibration.setCenters(centers)) {
        Serial.println("ОШИБКА: измеренные значения нейтрали вне допустимого диапазона.");
        return false;
    }

    if (!disarmForCalibrationChange()) {
        Serial.println("ОШИБКА: после измерения центра DAC не подтвердили ноль. Центр не принят.");
        return false;
    }
    Serial.println("Нейтраль записана:");
    for (uint8_t i = 0; i < 4; ++i) {
        Serial.print("CH");
        Serial.print(i + 1);
        Serial.print(" center=");
        Serial.print(centers[i]);
        Serial.println(" us");
    }
    Serial.println("Следующая команда: cal range start");
    return true;
}


bool initializeI2cBuses() {
    if (!primaryI2cInitialized) {
        primaryI2cInitialized =
            Wire.begin(Pins::I2C0_SDA, Pins::I2C0_SCL, 100000);
        if (!primaryI2cInitialized) {
            Serial.println("ОШИБКА запуска I2C0 (GPIO21/22).");
        }
    }

    if (!secondaryI2cInitialized) {
        secondaryI2cInitialized =
            secondaryI2c.begin(Pins::I2C1_SDA, Pins::I2C1_SCL, 100000);
        if (!secondaryI2cInitialized) {
            Serial.println("ОШИБКА запуска I2C1 (GPIO18/19).");
        }
    }

    // Шины независимы: неисправность одной не должна мешать проверке другой.
    return primaryI2cInitialized || secondaryI2cInitialized;
}

bool initializeDacDevices() {
    if (!initializeI2cBuses()) {
        Serial.println("ОШИБКА: обе I2C-шины недоступны.");
        return false;
    }

    const bool leftFound = primaryI2cInitialized && leftTrackDac.begin(Wire, 0x60);
    const bool rightFound = primaryI2cInitialized && rightTrackDac.begin(Wire, 0x61);
    const bool brushFound = secondaryI2cInitialized && brushDac.begin(secondaryI2c, 0x61);

    Serial.print("MCP4725 LEFT I2C0/0x60: ");
    Serial.println(leftFound ? "FOUND" : "NOT FOUND");
    Serial.print("MCP4725 RIGHT I2C0/0x61: ");
    Serial.println(rightFound ? "FOUND" : "NOT FOUND");
    Serial.print("MCP4725 BRUSH I2C1/0x61: ");
    Serial.println(brushFound ? "FOUND" : "NOT FOUND");

    return leftFound && rightFound && brushFound;
}

uint16_t speedToDacCode(float speed) {
    if (!isfinite(speed)) {
        return 0;
    }
    const float magnitude = constrain(fabsf(speed), 0.0f, 1.0f);
    return static_cast<uint16_t>(lroundf(magnitude * 4095.0f));
}

uint16_t trackSpeedToDacCode(float speed) {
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
    return static_cast<uint16_t>(lroundf(effectiveSpeed * 4095.0f));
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
                           bool permitted,
                           uint32_t nowMs) {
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
                Serial.println("ОШИБКА: не удалось сбросить DAC при снятии разрешения.");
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

    // Скорость задаётся модулем команды, направление выбирается SSR1/SSR2/SSR3.
    const uint16_t leftCode = trackSpeedToDacCode(drive.left);
    const uint16_t rightCode = trackSpeedToDacCode(drive.right);
    const uint16_t brushCode = speedToDacCode(brush.speed);

    const bool leftOk = leftTrackDac.writeRaw(leftCode);
    const bool rightOk = rightTrackDac.writeRaw(rightCode);
    const bool brushOk = brushDac.writeRaw(brushCode);

    if (!leftOk || !rightOk || !brushOk) {
        // При ошибке любой шины исключаем неполное/несогласованное управление.
        writeAllDacsZero();
        dacDevicesReady = false;
        radioDacWasEnabled = false;
        Serial.println("ОШИБКА записи DAC: все аналоговые задания сброшены; проверьте I2C.");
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
    Serial.print("DAC ");
    Serial.print(name);
    Serial.print(" code=");
    Serial.print(code);
    Serial.print("/4095 (");
    Serial.print((static_cast<float>(code) * 100.0f) / 4095.0f, 1);
    Serial.print("%): ");
    Serial.println(ok ? "WRITE OK" : "WRITE FAILED - check I2C/address/power");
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

    Serial.println("MCP4725 startup zero:");
    Serial.print("  LEFT: "); Serial.println(leftZero ? "OK" : "NO ACK");
    Serial.print("  RIGHT: "); Serial.println(rightZero ? "OK" : "NO ACK");
    Serial.print("  BRUSH: "); Serial.println(brushZero ? "OK" : "NO ACK");
}

void printDacStatus() {
    Serial.println("MCP4725 status:");
    Serial.print("  LEFT  I2C0 GPIO21/22 addr=0x60: ");
    Serial.println(leftTrackDac.probe() ? "ACK" : "NO ACK");
    Serial.print("  RIGHT I2C0 GPIO21/22 addr=0x61: ");
    Serial.println(rightTrackDac.probe() ? "ACK" : "NO ACK");
    Serial.print("  BRUSH I2C1 GPIO18/19 addr=0x61: ");
    Serial.println(brushDac.probe() ? "ACK" : "NO ACK");
    dacDevicesReady = leftTrackDac.isReady() && rightTrackDac.isReady() &&
                      brushDac.isReady();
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
    Serial.println("Неизвестный DAC. Используйте left, right или brush.");
    return false;
}

void scanI2cBus(TwoWire& bus, const char* busName) {
    Serial.print("I2C ");
    Serial.print(busName);
    Serial.println(" scan:");

    uint8_t found = 0;
    for (uint8_t address = 0x03; address <= 0x77; ++address) {
        bus.beginTransmission(address);
        const uint8_t error = bus.endTransmission();
        if (error == 0) {
            Serial.print("  найден адрес 0x");
            if (address < 0x10) Serial.print('0');
            Serial.println(address, HEX);
            ++found;
        }
    }

    if (found == 0) {
        Serial.println("  устройства не обнаружены");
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

    Serial.println("Сканирование завершено. Запись в DAC не выполнялась.");
}

void printCalibrationStatus() {
    Serial.println();
    Serial.print("Калибровка: ");
    Serial.println(radioCalibration.isReady() ? "ГОТОВА" : "НЕ ЗАВЕРШЕНА");

    if (radioCalibration.isCapturingRange()) {
        Serial.println("Сбор крайних значений: АКТИВЕН");
    }

    for (uint8_t i = 0; i < 4; ++i) {
        const AxisCalibration& axis = radioCalibration.getAxis(i);
        Serial.print("CH");
        Serial.print(i + 1);
        Serial.print(": min=");
        Serial.print(axis.minUs);
        Serial.print(" center=");
        Serial.print(axis.centerUs);
        Serial.print(" max=");
        Serial.print(axis.maxUs);
        Serial.print(" deadband=");
        Serial.print(axis.deadband, 3);
        Serial.print(" invert=");
        Serial.println(axis.inverted ? "ON" : "OFF");
    }
    Serial.println();
}

void printHelp() {
    Serial.println();
    Serial.println("Команды калибровки:");
    Serial.println("  help                         - показать команды");
    Serial.println("  cal status                   - показать настройки");
    Serial.println("  cal center                   - измерить нейтраль всех CH1-CH4 (2 секунды)");
    Serial.println("  cal range start              - начать запись минимумов и максимумов");
    Serial.println("  cal range stop               - завершить проверку диапазонов");
    Serial.println("  cal deadband <1-4> <значение> - CH3: 0.25–0.40; остальные каналы: 0.00–0.20");
    Serial.println("  cal invert <1-4> <on|off>    - инвертировать направление канала");
    Serial.println("  cal save                     - сохранить калибровку в NVS");
    Serial.println("  cal reset                    - удалить сохранённую калибровку");
    Serial.println("  i2c scan                     - поиск I2C-адресов (без записи в DAC)");
    Serial.println("  dac status                   - проверить три MCP4725");
    Serial.println("  dac zero                     - записать ноль во все три DAC");
    Serial.println("  dac left <0-4095>            - задать тестовый код левого DAC");
    Serial.println("  dac right <0-4095>           - задать тестовый код правого DAC");
    Serial.println("  dac brush <0-4095>           - задать тестовый код DAC щётки");
    Serial.println("  dac all <0-4095>             - задать одинаковый тестовый код всем DAC");
    Serial.println("  dac auto                     - вернуть автоматическое управление от CH1-CH3");
    Serial.println("  bts io test                  - проверить PWM GPIO25/26 при GPIO27 EN=LOW");
    Serial.println("  bts io stop                  - остановить тест BTS7960 и установить безопасные уровни");
    Serial.println("ТЕСТ DAC: моторные контроллеры и двигатели должны быть физически отключены.");
    Serial.println();
    Serial.println("Порядок: cal center -> cal range start -> пройти полный ход каждого органа");
    Serial.println("управления -> cal range stop -> cal status -> cal save.");
    Serial.println("Во время cal range start двигайте каждый орган до обоих крайних положений.");
    Serial.println();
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
                Serial.println("Автоматический режим DAC включён. Повторное разрешение только после нейтрали 250 мс.");
            } else {
                manualDacOverride = true;
                calibrationChangesPending = true;
                writePersistentCalibrationLock(true);
                radioCalibration.invalidate();
                Serial.println("Автоматический режим не включён: DAC не подтвердили ноль; все выходы остаются заблокированы.");
            }
            return;
        }

        // DAC-команды переведены в ручной тестовый режим.
        // Сначала снять радиоуправление и обнулить все каналы, затем задать тестовый код.
        if (!disarmForCalibrationChange()) {
            Serial.println("Тест DAC запрещён: не удалось подтвердить нулевые значения всех каналов.");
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
            Serial.println("Тест DAC остановлен: DAC не подтвердили ноль; все выходы остаются заблокированы.");
            return;
        }

        if (command == "dac zero") {
            const bool ok = writeAllDacsZero();
            Serial.println(ok ? "Все DAC установлены в ноль; ручной режим активен."
                              : "Ошибка записи нуля в один или несколько DAC.");
            return;
        }

        char dacName[12] = {0};
        int requestedCode = -1;
        if (sscanf(command.c_str(), "dac %11s %d", dacName, &requestedCode) == 2) {
            if (requestedCode < 0 || requestedCode > 4095) {
                Serial.println("Код DAC должен быть в диапазоне 0..4095.");
                return;
            }

            const uint16_t code = static_cast<uint16_t>(requestedCode);
            if (strcmp(dacName, "all") == 0) {
                const bool leftOk = writeDacCode(leftTrackDac, "LEFT", code);
                const bool rightOk = writeDacCode(rightTrackDac, "RIGHT", code);
                const bool brushOk = writeDacCode(brushDac, "BRUSH", code);
                Serial.println((leftOk && rightOk && brushOk)
                                   ? "Все три DAC записаны; ручной режим активен."
                                   : "Не все DAC подтвердили запись; проверьте I2C.");
            } else {
                writeNamedDac(dacName, code);
            }
            return;
        }

        Serial.println("Команды: dac status | dac zero | dac auto | dac left/right/brush <0..4095> | dac all <0..4095>");
        return;
    }

    if (command == "cal center") {
        captureNeutralCenters();
        return;
    }

    if (command == "cal range start") {
        if (!radioCalibration.hasCenters()) {
            Serial.println("Сначала выполните успешную команду cal center.");
            return;
        }
        if (!disarmForCalibrationChange()) {
            Serial.println("Сбор диапазонов запрещён: DAC не подтвердили ноль.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (!radioCalibration.beginRangeCapture()) {
            Serial.println("Сначала выполните успешную команду cal center.");
            return;
        }
        lastRangeNoticeMs = millis();
        Serial.println("Сбор диапазонов начат. Медленно переместите CH1-CH4 до обоих крайних положений.");
        Serial.println("Когда все четыре канала прошли полный ход, отправьте: cal range stop");
        return;
    }

    if (command == "cal range stop") {
        if (!radioCalibration.isCapturingRange()) {
            Serial.println("Сбор диапазонов не запущен. Выполните cal range start.");
            return;
        }
        if (!disarmForCalibrationChange()) {
            Serial.println("Проверка диапазона остановлена: DAC не подтвердили ноль; калибровка заблокирована.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (radioCalibration.finishRangeCapture()) {
            Serial.println("Диапазоны проверены. Выполните cal status, затем cal save.");
        } else {
            Serial.println("ОШИБКА: диапазон одного или нескольких каналов недостаточен либо нейтраль не находится между крайними значениями.");
            Serial.println("Повторите cal range start и пройдите полный ход каждого органа управления.");
        }
        return;
    }

    if (command == "cal save") {
        if (!radioCalibration.isReady()) {
            Serial.println("Сохранение невозможно: сначала завершите cal center и cal range.");
            return;
        }
        // Запись NVS может временно задержать цикл: сохраняем только после
        // снятия ARM и принудительного отключения доступных релейных выходов.
        if (!disarmForCalibrationChange()) {
            Serial.println("Сохранение отменено: DAC не подтвердили ноль, калибровка заблокирована.");
            return;
        }
        if (!markCalibrationChangesPending()) {
            return;
        }
        if (radioCalibration.save() && clearCalibrationChangesPending()) {
            Serial.println("Калибровка сохранена во внутреннюю память ESP32 (NVS); блокировка снята.");
        } else {
            Serial.println("ОШИБКА: калибровка не готова или запись в NVS не удалась. Выполните cal status.");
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
            Serial.println("Калибровка удалена из NVS и из оперативной памяти.");
        } else {
            Serial.println("ВНИМАНИЕ: калибровка очищена из RAM, но очистка NVS не подтверждена.");
        }
        return;
    }

    int channelNumber = 0;
    float deadband = 0.0f;
    if (sscanf(command.c_str(), "cal deadband %d %f", &channelNumber, &deadband) == 2) {
        if (channelNumber < 1 || channelNumber > 4) {
            Serial.println("Номер канала должен быть от 1 до 4.");
        } else {
            const float minAllowed = channelNumber == 3 ? 0.25f : 0.0f;
            const float maxAllowed = channelNumber == 3 ? 0.40f : 0.20f;
            if (!radioCalibration.isReady()) {
                Serial.println("Сначала выполните полную калибровку каналов.");
                return;
            }
            if (!isfinite(deadband) || deadband < minAllowed || deadband > maxAllowed) {
                Serial.println(channelNumber == 3
                    ? "Ошибка: для CH3 мёртвая зона должна быть 0.25–0.40."
                    : "Ошибка: для CH1/CH2/CH4 мёртвая зона должна быть 0.00–0.20.");
                return;
            }
            // Сначала снять разрешение и подтвердить нулевые значения DAC.
            if (!disarmForCalibrationChange()) {
                Serial.println("Изменение отменено: DAC не подтвердили ноль.");
                return;
            }
            if (!markCalibrationChangesPending()) {
                return;
            }
            if (radioCalibration.setDeadband(
                    static_cast<uint8_t>(channelNumber - 1), deadband)) {
                Serial.println("Мёртвая зона изменена. Для сохранения выполните cal save.");
            } else {
                Serial.println(channelNumber == 3
                    ? "Ошибка: для CH3 мёртвая зона должна быть 0.25–0.40."
                    : "Ошибка: для CH1/CH2/CH4 мёртвая зона должна быть 0.00–0.20.");
            }
        }
        return;
    }

    char invertText[8] = {0};
    if (sscanf(command.c_str(), "cal invert %d %7s", &channelNumber, invertText) == 2) {
        if (channelNumber < 1 || channelNumber > 4) {
            Serial.println("Номер канала должен быть от 1 до 4.");
        } else {
            String state(invertText);
            if (state == "on" || state == "1" ||
                state == "off" || state == "0") {
                if (!radioCalibration.isReady()) {
                    Serial.println("Сначала выполните полную калибровку каналов.");
                    return;
                }
                if (!disarmForCalibrationChange()) {
                    Serial.println("Изменение отменено: DAC не подтвердили ноль.");
                    return;
                }
                if (!markCalibrationChangesPending()) {
                    return;
                }
                const bool inverted = (state == "on" || state == "1");
                radioCalibration.setInverted(
                    static_cast<uint8_t>(channelNumber - 1), inverted);
                Serial.print("Инверсия ");
                Serial.print(inverted ? "включена" : "выключена");
                Serial.println(". Для сохранения выполните cal save.");
            } else {
                Serial.println("Укажите on или off.");
            }
        }
        return;
    }

    Serial.println("Неизвестная команда. Введите help.");
}

void pollSerialCommands() {
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());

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
            Serial.println("Команда слишком длинная. Введите help.");
        }
    }
}
} // namespace

void setup() {
    releasePowerStagePins();

    // Сразу после безопасной настройки выводов актуатора перевести SSR в OFF.
    // При active-LOW сначала выставляется HIGH, затем GPIO становится OUTPUT.
    // Это должно произойти до любой задержки на проверку сервисной перемычки.
    relayController.begin();

    const bool serviceWifiJumperInstalled = readServiceWifiJumperAtStartup();

    Serial.begin(Config::SERIAL_BAUD);
    delay(150);
    beginBts7960Pwm();
    radioInput.begin();

    // При старте пытаемся инициализировать все три MCP4725 и записать
    // нулевой код в volatile DAC register. EEPROM микросхем не изменяется.
    zeroAllDacsAtStartup();

    bool persistentOutputLock = false;
    const bool outputLockRead = readPersistentOutputFaultLock(persistentOutputLock);
    if (!outputLockRead) {
        outputFaultLock = true;
        writePersistentOutputFaultLock(true);
        Serial.println("ОШИБКА чтения блокировки DAC из NVS. Силовые выходы заблокированы.");
    } else if (persistentOutputLock) {
        // Даже после восстановления DAC сначала требуем устойчивую нейтраль
        // всех каналов, прежде чем снять аппаратно-программную блокировку.
        outputFaultLock = true;
        outputFaultRecoveryPending = dacDevicesReady;
        Serial.println(dacDevicesReady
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
            Serial.println("ОШИБКА чтения статуса калибровки в NVS. Работа заблокирована по безопасному режиму.");
        } else {
            Serial.println("Незавершённая калибровка обнаружена после перезапуска. Старый профиль не активирован.");
        }
    } else if (radioCalibration.load()) {
        Serial.println("Сохранённая калибровка загружена из NVS.");
    } else {
        Serial.println("Калибровка не найдена или недействительна. Каналы отображаются как UNCAL.");
    }

    Serial.println();
    Serial.println("Гусеничная платформа: калибровка радиоуправления MC8RE-V2");
    Serial.println("Входы радио: logical CH1 <- GPIO35 (physical CH2), logical CH2 <- GPIO34 (physical CH1).");
    Serial.println("Назначение: CH1 -> STEERING | CH2 -> THROTTLE | CH3 -> BRUSH | CH4 -> ACTUATOR.");
    Serial.println("CH3 brush switch: negative / neutral / positive; neutral band +/-25%.");
    Serial.println("Нормализованные значения доступны только после успешной калибровки.");
    Serial.println("SSR1->LEFT_TRACK GPIO16 | SSR2->RIGHT_TRACK GPIO17 | SSR3->BRUSH GPIO13 | SSR4 DISABLED (GPIO23 fixed HIGH).");
    Serial.println(Config::RELAY_GPIO_OUTPUTS_ENABLED
                       ? "SSR GPIO outputs ENABLED (bench): GPIO16/17/13."
                       : "SSR GPIO outputs DISABLED: pins remain INPUT.");
    Serial.println(Config::BENCH_TEST_MODE
                       ? "BENCH MODE: SSR1-SSR3 enabled; BTS7960 EN remains LOW unless safety gates are opened."
                       : "NORMAL MODE: SSR4 unused; BTS7960 remains protected by actuator safety gates.");
    Serial.println("MCP4725 connected: I2C0 0x60 LEFT, 0x61 RIGHT; I2C1 0x61 BRUSH.");
    Serial.println("IMPORTANT: with MCP4725 VCC=5V, use bidirectional I2C level shifter: ESP32 side 3.3V.");
    Serial.println("Never connect 5V-pulled SDA/SCL directly to ESP32 GPIO.");
    Serial.println("Radio-to-DAC control: CH1/CH2 -> Tank Mixing -> LEFT/RIGHT DAC; CH3 -> BRUSH DAC.");
    Serial.println("BTS7960: RPWM=GPIO25, LPWM=GPIO26, R_EN+L_EN=GPIO27.");
    Serial.println(Config::ACTUATOR_OUTPUTS_ENABLED && Config::ACTUATOR_LIMITS_CONFIGURED
                       ? "BTS7960 CH4 radio control ENABLED: full proportional PWM range."
                       : "BTS7960 actuator output DISABLED by configuration.");
    Serial.println("Старт: ARM сразу после загрузки калибровки и появления валидных PWM CH1-CH4.");
    Serial.println("После потери сигнала/изменения калибровки повторный ARM только после нейтрали 250 мс.");
    Serial.println("SSR polarity: ACTIVE LOW (bench assumption); idle=HIGH, active=LOW.");
    Serial.println("Перед движением стиков проверьте, что при старте все SSR не активны.");
    Serial.println("Команда i2c scan ищет I2C-адреса, не записывая данные в DAC.");
    printHelp();

    if (serviceWifiJumperInstalled) {
        Serial.println("Сервисная перемычка GPIO14-GND обнаружена: запускаю Wi-Fi и веб-калибровку.");
        webServiceEnabled = webServerBegin();
        if (!webServiceEnabled) {
            webServerDisable();
            Serial.println("ОШИБКА: сервисная точка доступа не запущена.");
        }
    } else {
        webServiceEnabled = false;
        webServerDisable();
        Serial.println("Сервисная перемычка не установлена: Wi-Fi и веб-интерфейс выключены.");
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
    Serial.print(" | ");
    printChannel("CH2", 1, snapshot.ch2);
    Serial.print(" | ");
    printChannel("CH3", 2, snapshot.ch3);
    Serial.print(" | ");
    printChannel("CH4", 3, snapshot.ch4);

    Serial.print(" | all PWM valid: ");
    Serial.print(snapshot.allChannelsValid ? "YES" : "NO");
    Serial.print(" | SAFETY=");

    switch (safety.state) {
        case RadioSafetyState::WAIT_FOR_VALID_INPUTS:
            Serial.print("WAIT_FOR_VALID_INPUTS"); break;
        case RadioSafetyState::WAIT_FOR_NEUTRAL:
            Serial.print("WAIT_FOR_NEUTRAL"); break;
        case RadioSafetyState::ARMING_NEUTRAL:
            Serial.print("ARMING_NEUTRAL"); break;
        case RadioSafetyState::ARMED:
            Serial.print("ARMED"); break;
        case RadioSafetyState::SIGNAL_LOST:
            Serial.print("SIGNAL_LOST"); break;
    }

    Serial.print(" neutral_ms=");
    Serial.print(safety.neutralStableMs);
    Serial.print(" | DRIVE ");
    if (drive.valid) {
        Serial.print("L=");
        Serial.print(drive.left, 3);
        Serial.print(" R=");
        Serial.println(drive.right, 3);
    } else {
        Serial.println("BLOCKED (GLOBAL SAFETY / CH1 / CH2)");
    }

    Serial.print(" | SSR_OUTPUT_GATE=");
    Serial.print(relays.outputsPermitted ? "OPEN" : "CLOSED");
    Serial.print(" SSR1_LEFT_TRACK_GPIO16=");
    Serial.print(relays.ch1Reverse ? "ACTIVE" : "INACTIVE");
    Serial.print(" SSR2_RIGHT_TRACK_GPIO17=");
    Serial.print(relays.ch2Reverse ? "ACTIVE" : "INACTIVE");
    Serial.print(" SSR3_CH3_GPIO13=");
    Serial.print(relays.ch3Reverse ? "ACTIVE" : "INACTIVE");
    Serial.println(" SSR4_GPIO23=DISABLED");
    Serial.print("DAC_CODES LEFT=");
    Serial.print(lastLeftDacCode);
    Serial.print(" RIGHT=");
    Serial.print(lastRightDacCode);
    Serial.print(" BRUSH=");
    Serial.print(lastBrushDacCode);
    Serial.print(" MODE=");
    Serial.println(manualDacOverride ? "MANUAL" : (dacDevicesReady ? "RADIO/AUTO" : "DAC_FAULT"));

    Serial.print("BRUSH ");
    if (brush.valid) {
        Serial.print("DAC_CMD=");
        Serial.print(brush.speed, 3);
        Serial.print(" SSR3_REVERSE_REQUEST=");
        Serial.print(brush.reverse ? "ON" : "OFF");
        Serial.print(" STATE=");

        switch (brush.state) {
            case BrushState::IDLE: Serial.println("IDLE"); break;
            case BrushState::RUNNING: Serial.println("RUNNING"); break;
            case BrushState::RAMPING_DOWN_FOR_REVERSAL: Serial.println("RAMP_DOWN"); break;
            case BrushState::STOP_DWELL: Serial.println("STOP_DWELL"); break;
            case BrushState::CONTACT_SETTLE: Serial.println("CONTACT_SETTLE"); break;
        }
    } else {
        Serial.println("BLOCKED (GLOBAL SAFETY / CH3)");
    }

    Serial.print("ACTUATOR CH4_REQUEST=");
    if (actuatorInput.valid && snapshot.ch4.valid) {
        Serial.print(actuatorInput.value, 3);
    } else {
        Serial.print("INVALID");
    }
    Serial.print(" DIRECTION=");
    Serial.print(actuator.direction);
    Serial.print(" RPWM_CMD=");
    Serial.print(actuator.rpwm);
    Serial.print(" LPWM_CMD=");
    Serial.print(actuator.lpwm);
    Serial.print(" ENABLE_REQUEST=");
    Serial.print(actuator.enable ? "ON" : "OFF");
    Serial.print(" STATE=");

    switch (actuator.state) {
        case ActuatorState::STOPPED: Serial.println("STOPPED"); break;
        case ActuatorState::EXTENDING: Serial.println("EXTENDING"); break;
        case ActuatorState::RETRACTING: Serial.println("RETRACTING"); break;
        case ActuatorState::RAMP_DOWN: Serial.println("RAMP_DOWN"); break;
        case ActuatorState::DIRECTION_DEADTIME: Serial.println("DIRECTION_DEADTIME"); break;
        case ActuatorState::BLOCKED_SIGNAL: Serial.println("BLOCKED_SIGNAL"); break;
        case ActuatorState::BLOCKED_GLOBAL_SAFETY: Serial.println("BLOCKED_GLOBAL_SAFETY"); break;
        case ActuatorState::BLOCKED_LIMITS_NOT_CONFIGURED:
            Serial.println("BLOCKED_LIMITS_NOT_CONFIGURED"); break;
        case ActuatorState::BLOCKED_LIMIT: Serial.println("BLOCKED_LIMIT"); break;
        case ActuatorState::FAULT_BOTH_LIMITS: Serial.println("FAULT_BOTH_LIMITS"); break;
    }
}


void processWebCalibrationCommands() {
    WebCalibrationCommand command{};
    if (!webServerTakeCalibrationCommand(command)) {
        return;
    }

    bool success = false;
    const char* message = "Неизвестная команда калибровки.";

    switch (command.type) {
        case WebCalibrationCommandType::CENTER:
            success = captureNeutralCenters();
            message = success
                ? "Центр измерен. Теперь соберите минимумы и максимумы каналов."
                : "Ошибка измерения центра. Проверьте сигнал и неподвижность органов управления.";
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

    Serial.printf("[WEB CAL] request=%lu result=%s: %s\n",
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

    // 3. Общее разрешение: валидны все каналы и все органы управления
    // удерживаются в нейтрали заданное время после включения/потери сигнала.
    const RadioSafetyStatus safetyStatus = radioSafety.update(
        steering.value, throttle.value, brushInput.value, actuatorInput.value,
        allCalibratedInputsValid, radioCalibration.isReady(), nowMs);

    if (outputFaultRecoveryPending) {
        if (dacDevicesReady && allCalibratedInputsValid && safetyStatus.neutral) {
            if (outputFaultNeutralSinceMs == 0) {
                outputFaultNeutralSinceMs = nowMs;
            } else if (nowMs - outputFaultNeutralSinceMs >= Config::RADIO_ARM_NEUTRAL_HOLD_MS) {
                if (writePersistentOutputFaultLock(false)) {
                    outputFaultLock = false;
                    outputFaultRecoveryPending = false;
                    Serial.println("Устойчивая нейтраль подтверждена. Блокировка силовых выходов снята.");
                } else {
                    outputFaultRecoveryPending = false;
                    Serial.println("ОШИБКА NVS: не удалось снять блокировку DAC. Перезапустите ESP32 после проверки памяти.");
                }
            }
        } else {
            outputFaultNeutralSinceMs = 0;
        }
    }

    const bool globalPermit =
        safetyStatus.armed && !calibrationChangesPending &&
        !manualDacOverride && !outputFaultLock;

    // Публикуем только диагностический снимок для веб-панели 20 раз в секунду.
    // HTTP-задача читает копию снимка и не обращается к объектам управления.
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

        webServerUpdateTelemetry(webSnapshot);
    }

    // 4. Рассчитать команды гусениц, щётки и актуатора. Физические DAC
    // управляются от радио только при валидных входах и разрешении безопасности.
    const DriveCommand drive = driveController.update(
        throttle.value, steering.value, nowMs,
        allCalibratedInputsValid && globalPermit);
    const BrushCommand brush = brushController.update(
        brushInput.value, nowMs,
        allCalibratedInputsValid && globalPermit);

    // CH4 напрямую задаёт направление и относительную скорость актуатора.
    // Крайние положения должны аппаратно ограничиваться встроенными концевиками актуатора.
    const ActuatorCommand actuator = actuatorController.update(
        actuatorInput.value, nowMs,
        allCalibratedInputsValid,
        Config::ACTUATOR_LIMITS_CONFIGURED,
        false, false,
        globalPermit);

    updateBts7960Outputs(actuator, globalPermit, allCalibratedInputsValid, nowMs);

    // 5. Сформировать команды только для используемых реле SSR1–SSR3.
    // Радиоканал CH4 остаётся отдельным входом актуатора, но реле не включает.
    const bool radioDacPermit =
        allCalibratedInputsValid && globalPermit && drive.valid && brush.valid;
    const bool dacOutputsHealthy =
        updateRadioDacOutputs(drive, brush, radioDacPermit, nowMs);

    // В стендовом режиме проверка SSR не должна зависеть от наличия всех трёх DAC:
    // это позволяет отдельно проверить релейную плату. Глобальная радиоблокировка
    // и проверка валидности всех каналов остаются обязательными.
    // В рабочем режиме исправность DAC по-прежнему является обязательным условием.
    const bool relayPermit = relayControlPermit(
        globalPermit, dacOutputsHealthy, Config::BENCH_TEST_MODE);

    const RelayRequests relayRequests = mapRelayRequests(
        drive.left, drive.right,
        brush.reverse,
        allCalibratedInputsValid && drive.valid && brush.valid,
        relayPermit,
        Config::RELAY_CHANNEL_REVERSE_THRESHOLD);

    const RelayOutputState relayState = relayController.update(relayRequests);

    // 6. Диагностика обновляется 4 раза в секунду, не блокируя цикл.
    if (nowMs - lastDiagnosticMs >= Config::SERIAL_TELEMETRY_INTERVAL_MS) {
        lastDiagnosticMs = nowMs;
        printDiagnostics(snapshot, safetyStatus, drive, relayState,
                         brush, actuator, actuatorInput);
    }

    if (radioCalibration.isCapturingRange() && nowMs - lastRangeNoticeMs >= 2000) {
        lastRangeNoticeMs = nowMs;
        Serial.println("Сбор диапазонов активен: продолжайте проходить полный ход всех каналов.");
    }

    delay(1);
}
