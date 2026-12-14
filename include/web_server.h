#pragma once

#include <stdint.h>

// Локальный сервисный веб-интерфейс ESP32.
// Сервер работает в собственной задаче ESP-IDF и не обслуживает HTTP в loop().
struct WebChannelTelemetry {
    uint16_t pulseUs = 0;
    uint32_t ageMs = 0;
    float normalizedValue = 0.0f;
    bool signalValid = false;
    bool calibratedValid = false;
};

struct WebTelemetrySnapshot {
    WebChannelTelemetry channels[4];
    uint32_t updatedAtMs = 0;
    bool calibrationReady = false;
    bool allChannelsValid = false;
    bool armed = false;
};

bool webServerBegin();
// Вызывается из основного loop(); HTTP-обработчики получают только копию снимка.
void webServerUpdateTelemetry(const WebTelemetrySnapshot& snapshot);
