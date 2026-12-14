#pragma once

#include <Arduino.h>
#include "radio_input.h"
#include "config.h"

struct AxisCalibration {
    uint16_t minUs = 1000;
    uint16_t centerUs = 1500;
    uint16_t maxUs = 2000;
    float deadband = Config::RADIO_DEFAULT_DEADBAND;
    bool inverted = false;
};

struct CalibratedChannel {
    float value = 0.0f; // Нормализованное значение от -1.0 до +1.0.
    bool valid = false;
};

class RadioCalibration {
public:
    bool load();
    bool save();
    bool reset(); // false, если не удалось очистить NVS; RAM очищается в любом случае.

    bool setCenters(const uint16_t centers[4]);
    bool beginRangeCapture();
    void updateRangeCapture(const RadioSnapshot& snapshot);
    bool finishRangeCapture();

    bool setDeadband(uint8_t channelIndex, float deadband);
    bool setInverted(uint8_t channelIndex, bool inverted);

    bool isReady() const;
    bool hasCenters() const;
    bool isCapturingRange() const;
    void invalidate();
    const AxisCalibration& getAxis(uint8_t channelIndex) const;
    CalibratedChannel normalize(uint8_t channelIndex,
                                const RadioChannelReading& reading) const;

private:
    static constexpr uint8_t CHANNEL_COUNT = 4;
    AxisCalibration axes_[CHANNEL_COUNT];
    uint16_t capturedMin_[CHANNEL_COUNT]{};
    uint16_t capturedMax_[CHANNEL_COUNT]{};
    bool rangeCapturing_ = false;
    bool ready_ = false;
    bool centersSet_ = false;

    bool validateAxis(const AxisCalibration& axis, uint8_t channelIndex) const;
};
