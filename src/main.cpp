#include <Arduino.h>
#include <stdio.h>
#include <Wire.h>

#include "pins.h"
#include "config.h"
#include "radio_input.h"
#include "radio_calibration.h"
#include "drive_control.h"
#include "brush_control.h"
#include "actuator_control.h"
#include "radio_safety.h"
#include "relay_control.h"

namespace {
RadioInput radioInput;
TwoWire secondaryI2c(1);
bool i2cBusesInitialized = false;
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
    Pins::RELAY_LEFT_REVERSE, Pins::RELAY_RIGHT_REVERSE,
    Pins::RELAY_BRUSH_REVERSE, Pins::RELAY_ACTUATOR_REVERSE,
    Config::RELAY_LEFT_ACTIVE_LOW, Config::RELAY_RIGHT_ACTIVE_LOW,
    Config::RELAY_BRUSH_ACTIVE_LOW, Config::RELAY_ACTUATOR_ACTIVE_LOW,
    Config::RELAY_GPIO_OUTPUTS_ENABLED,
    Config::TRACK_RELAY_DIRECTION_DWELL_MS, Config::TRACK_RELAY_ZERO_THRESHOLD);
uint32_t lastDiagnosticMs = 0;
uint32_t lastRangeNoticeMs = 0;
char commandBuffer[96];
size_t commandLength = 0;

void releasePowerStagePins() {
    // Выходы силовой части остаются высокоомными на этапе настройки радиоканалов.
    // Аппаратные цепи должны независимо обеспечивать безопасное состояние.
    // SSR1-SSR4 are initialized separately by RelayController.begin().
    pinMode(Pins::ACTUATOR_RPWM, INPUT);
    pinMode(Pins::ACTUATOR_LPWM, INPUT);
    pinMode(Pins::ACTUATOR_ENABLE, INPUT);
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

    driveController.reset();
    brushController.reset();
    actuatorController.reset();
    radioSafety.reset();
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
    // Только поиск адресов: команды записи в регистры DAC не выполняются.
    if (!i2cBusesInitialized) {
        const bool primaryOk = Wire.begin(Pins::I2C0_SDA, Pins::I2C0_SCL, 100000);
        const bool secondaryOk = secondaryI2c.begin(
            Pins::I2C1_SDA, Pins::I2C1_SCL, 100000);
        i2cBusesInitialized = primaryOk && secondaryOk;

        if (!primaryOk) Serial.println("ОШИБКА запуска I2C0.");
        if (!secondaryOk) Serial.println("ОШИБКА запуска I2C1.");
        if (!i2cBusesInitialized) return;
    }

    scanI2cBus(Wire, "0 (GPIO21/22)");
    scanI2cBus(secondaryI2c, "1 (GPIO18/19)");
    Serial.println("Сканирование завершено. DAC output не изменялся.");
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
    Serial.println("  cal deadband <1-4> <0.00-0.20> - задать мёртвую зону канала");
    Serial.println("  cal invert <1-4> <on|off>    - инвертировать направление канала");
    Serial.println("  cal save                     - сохранить калибровку в NVS");
    Serial.println("  cal reset                    - удалить сохранённую калибровку");
    Serial.println("  i2c scan                     - поиск устройств на I2C0 и I2C1 (без записи в DAC)");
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
        scanI2cBuses();
        return;
    }

    if (command == "cal center") {
        captureNeutralCenters();
        return;
    }

    if (command == "cal range start") {
        if (!radioCalibration.beginRangeCapture()) {
            Serial.println("Сначала выполните cal center.");
            return;
        }
        driveController.reset();
        brushController.reset();
        actuatorController.reset();
        radioSafety.reset();
        lastRangeNoticeMs = millis();
        Serial.println("Сбор диапазонов начат. Медленно переместите CH1-CH4 до обоих крайних положений.");
        Serial.println("Когда все четыре канала прошли полный ход, отправьте: cal range stop");
        return;
    }

    if (command == "cal range stop") {
        if (radioCalibration.finishRangeCapture()) {
            driveController.reset();
            brushController.reset();
            actuatorController.reset();
            radioSafety.reset();
            Serial.println("Диапазоны проверены. Выполните cal status, затем cal save.");
        } else {
            Serial.println("ОШИБКА: диапазон одного или нескольких каналов недостаточен либо нейтраль не находится между крайними значениями.");
            Serial.println("Повторите cal range start и пройдите полный ход каждого органа управления.");
        }
        return;
    }

    if (command == "cal save") {
        if (radioCalibration.save()) {
            Serial.println("Калибровка сохранена во внутреннюю память ESP32 (NVS).");
        } else {
            Serial.println("ОШИБКА: калибровка не готова или запись в NVS не удалась. Выполните cal status.");
        }
        return;
    }

    if (command == "cal reset") {
        radioCalibration.reset();
        driveController.reset();
        brushController.reset();
        actuatorController.reset();
        radioSafety.reset();
        Serial.println("Калибровка удалена из NVS. До повторной настройки каналы имеют статус UNCAL.");
        return;
    }

    int channelNumber = 0;
    float deadband = 0.0f;
    if (sscanf(command.c_str(), "cal deadband %d %f", &channelNumber, &deadband) == 2) {
        if (channelNumber < 1 || channelNumber > 4 ||
            !radioCalibration.setDeadband(static_cast<uint8_t>(channelNumber - 1), deadband)) {
            Serial.println("Неверные параметры. Допустимо: cal deadband 1 0.04 (мёртвая зона 0.00–0.20).");
        } else {
            driveController.reset();
            brushController.reset();
            actuatorController.reset();
            radioSafety.reset();
            Serial.println("Мёртвая зона изменена. Для сохранения выполните cal save.");
        }
        return;
    }

    char invertText[8] = {0};
    if (sscanf(command.c_str(), "cal invert %d %7s", &channelNumber, invertText) == 2) {
        if (channelNumber < 1 || channelNumber > 4) {
            Serial.println("Номер канала должен быть от 1 до 4.");
        } else {
            String state(invertText);
            if (state == "on" || state == "1") {
                radioCalibration.setInverted(static_cast<uint8_t>(channelNumber - 1), true);
                driveController.reset();
                brushController.reset();
                actuatorController.reset();
                radioSafety.reset();
                Serial.println("Инверсия включена. Для сохранения выполните cal save.");
            } else if (state == "off" || state == "0") {
                radioCalibration.setInverted(static_cast<uint8_t>(channelNumber - 1), false);
                driveController.reset();
                brushController.reset();
                actuatorController.reset();
                radioSafety.reset();
                Serial.println("Инверсия выключена. Для сохранения выполните cal save.");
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
    Serial.begin(Config::SERIAL_BAUD);
    delay(150);

    relayController.begin();
    radioInput.begin();

    if (radioCalibration.load()) {
        Serial.println("Сохранённая калибровка загружена из NVS.");
    } else {
        Serial.println("Калибровка не найдена. Каналы отображаются как UNCAL.");
    }

    Serial.println();
    Serial.println("Гусеничная платформа: калибровка радиоуправления MC8RE-V2");
    Serial.println("CH1 GPIO34 | CH2 GPIO35 | CH3 GPIO32 | CH4 GPIO33");
    Serial.println("Нормализованные значения доступны только после успешной калибровки.");
    Serial.println("SSR1 GPIO16, SSR2 GPIO17, SSR3 GPIO13, SSR4 GPIO23: outputs initialized inactive.");
    Serial.println("DAC outputs and actuator bridge remain disabled.");
    Serial.println("Общая блокировка: калибровка + все CH1-CH4 валидны + нейтраль 1500 мс.");
    Serial.println("CH4 -> расчёт BTS7960 заблокирован до проверки концевиков.");
    Serial.println("Команда i2c scan ищет I2C-адреса, не записывая данные в DAC.");
    printHelp();
}

void loop() {
    pollSerialCommands();

    const RadioSnapshot snapshot = radioInput.read();
    radioCalibration.updateRangeCapture(snapshot);

    const CalibratedChannel steering = radioCalibration.normalize(0, snapshot.ch1);
    const CalibratedChannel throttle = radioCalibration.normalize(1, snapshot.ch2);
    const CalibratedChannel brushInput = radioCalibration.normalize(2, snapshot.ch3);
    const CalibratedChannel actuatorInput = radioCalibration.normalize(3, snapshot.ch4);

    const uint32_t nowMs = millis();
    const bool allCalibratedInputsValid =
        snapshot.allChannelsValid &&
        steering.valid && throttle.valid && brushInput.valid && actuatorInput.valid;

    const RadioSafetyStatus safetyStatus = radioSafety.update(
        steering.value, throttle.value, brushInput.value, actuatorInput.value,
        allCalibratedInputsValid, radioCalibration.isReady(), nowMs);

    const bool globalPermit = safetyStatus.armed;
    const DriveCommand driveTarget = DriveMixer::mix(throttle.value, steering.value);
    const DriveCommand drive = driveController.update(
        throttle.value, steering.value, nowMs,
        allCalibratedInputsValid && globalPermit);
    const BrushCommand brush = brushController.update(
        brushInput.value, nowMs,
        allCalibratedInputsValid && globalPermit);

    // Физические концевики пока не подключены/не назначены, поэтому движение заблокировано.
    const ActuatorCommand actuator = actuatorController.update(
        actuatorInput.value, nowMs,
        allCalibratedInputsValid,
        Config::ACTUATOR_LIMITS_CONFIGURED,
        false, false);

    const RelayOutputState relayState = relayController.update(
        driveTarget.left, driveTarget.right,
        drive.left, drive.right,
        brush.reverse,
        actuatorInput.valid && actuatorInput.value < -Config::ACTUATOR_ACTIVATION_THRESHOLD,
        Config::ACTUATOR_LIMITS_CONFIGURED && Config::ACTUATOR_OUTPUTS_ENABLED && actuator.valid,
        allCalibratedInputsValid && driveTarget.valid && brush.valid,
        globalPermit,
        nowMs);

    if (nowMs - lastDiagnosticMs >= 250) {
        lastDiagnosticMs = nowMs;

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
        switch (safetyStatus.state) {
            case RadioSafetyState::WAIT_FOR_VALID_INPUTS: Serial.print("WAIT_FOR_VALID_INPUTS"); break;
            case RadioSafetyState::WAIT_FOR_NEUTRAL: Serial.print("WAIT_FOR_NEUTRAL"); break;
            case RadioSafetyState::ARMING_NEUTRAL: Serial.print("ARMING_NEUTRAL"); break;
            case RadioSafetyState::ARMED: Serial.print("ARMED"); break;
            case RadioSafetyState::SIGNAL_LOST: Serial.print("SIGNAL_LOST"); break;
        }
        Serial.print(" neutral_ms=");
        Serial.print(safetyStatus.neutralStableMs);
        Serial.print(" | DRIVE ");
        if (drive.valid) {
            Serial.print("L=");
            Serial.print(drive.left, 3);
            Serial.print(" R=");
            Serial.println(drive.right, 3);
        } else {
            Serial.println("BLOCKED (GLOBAL SAFETY / CH1 / CH2)");
        }

        Serial.print(" | SSR_OUTPUTS ");
        Serial.print("SSR1_GPIO16=");
        Serial.print(relayState.leftReverse ? "ACTIVE" : "INACTIVE");
        Serial.print(" SSR2_GPIO17=");
        Serial.print(relayState.rightReverse ? "ACTIVE" : "INACTIVE");
        Serial.print(" SSR3_GPIO13=");
        Serial.print(relayState.brushReverse ? "ACTIVE" : "INACTIVE");
        Serial.print(" SSR4_GPIO23=");
        Serial.print(relayState.actuatorReverse ? "ACTIVE" : "INACTIVE");
        Serial.print(" LEFT_DRIVE_GATE=");
        Serial.print(relayState.leftDirectionReady ? "READY" : "BLOCKED");
        Serial.print(" RIGHT_DRIVE_GATE=");
        Serial.println(relayState.rightDirectionReady ? "READY" : "BLOCKED");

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
            case ActuatorState::BLOCKED_LIMITS_NOT_CONFIGURED: Serial.println("BLOCKED_LIMITS_NOT_CONFIGURED"); break;
            case ActuatorState::BLOCKED_LIMIT: Serial.println("BLOCKED_LIMIT"); break;
            case ActuatorState::FAULT_BOTH_LIMITS: Serial.println("FAULT_BOTH_LIMITS"); break;
        }
    }

    if (radioCalibration.isCapturingRange() && nowMs - lastRangeNoticeMs >= 2000) {
        lastRangeNoticeMs = nowMs;
        Serial.println("Сбор диапазонов активен: продолжайте проходить полный ход всех каналов.");
    }

    delay(1);
}
