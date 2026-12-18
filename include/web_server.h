#pragma once

#include <stdint.h>

// Локальный сервисный веб-интерфейс ESP32.
// HTTP-сервер работает в отдельной задаче ESP-IDF.
enum class WebCalibrationCommandType : uint8_t {
    CENTER,
    RANGE_START,
    RANGE_STOP,
    SAVE,
    RESET,
    SET_AXIS
};

struct WebCalibrationCommand {
    uint32_t requestId = 0;
    WebCalibrationCommandType type = WebCalibrationCommandType::CENTER;
    uint8_t channel = 0; // Номер канала 1..4.
    float deadband = 0.0f;
    bool inverted = false;
};

struct WebChannelTelemetry {
    uint16_t pulseUs = 0;
    uint32_t ageMs = 0;
    float normalizedValue = 0.0f;
    bool signalValid = false;
    bool calibratedValid = false;
};

struct WebCalibrationAxisTelemetry {
    uint16_t minUs = 0;
    uint16_t centerUs = 0;
    uint16_t maxUs = 0;
    float deadband = 0.0f;
    bool inverted = false;
};

struct WebTelemetrySnapshot {
    // Индексы: 0..3 = CH1..CH4, 4 = CH7, 5 = CH8.
    WebChannelTelemetry channels[6];
    WebCalibrationAxisTelemetry axes[4];
    uint32_t updatedAtMs = 0;
    uint8_t leftDacCode = 0;
    uint8_t rightDacCode = 0;
    bool brushOutputActive = false;
    bool outputsReady = false;
    uint8_t speedLimitPercent = 0;
    uint8_t radioSafetyState = 0;
    bool calibrationReady = false;
    bool calibrationPendingSave = false;
    bool centersSet = false;
    bool rangeCapturing = false;
    bool allChannelsValid = false;
    bool armed = false;
    bool radioNeutral = false;
    bool sbusFrameFresh = false;
    bool sbusFailsafe = false;
    bool sbusFrameLost = false;
    bool sbusPersistentFrameLoss = false;
    bool ch3ReceiverFailsafe = false;
    bool brushRadioPermitted = false;
    bool brushCommandValid = false;
    float brushCommandSpeed = 0.0f;
    bool gpio18ReadbackHigh = false;
    uint16_t servoOutputPulseUs = 0;
    bool servoRadioPermitted = false;
    bool relaySsr1 = false;
    bool relaySsr2 = false;
    bool relaySsr3 = false;
    bool relayOutputsPermitted = false;
};

void webServerDisable();
bool webServerBegin();
bool webServerHasClients();
void webServerUpdateTelemetry(const WebTelemetrySnapshot& snapshot);

// HTTP-обработчики только ставят запрос в очередь. Изменения RadioCalibration
// выполняет основной цикл ESP32 через webServerTakeCalibrationCommand().
bool webServerTakeCalibrationCommand(WebCalibrationCommand& command);
void webServerReportCalibrationCommand(uint32_t requestId,
                                       bool success,
                                       const char* message);

