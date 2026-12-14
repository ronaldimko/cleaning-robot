#include "radio_calibration.h"

#include <Preferences.h>
#include <math.h>
#include "config.h"

namespace {
// Версия 2: логические CH1/CH2 привязаны к GPIO наоборот; требуется повторная калибровка.
constexpr uint8_t CALIBRATION_VERSION = 2;
constexpr uint16_t MIN_SIDE_SPAN_US = 100;
constexpr float MIN_DEADBAND = 0.0f;
constexpr float MAX_STANDARD_DEADBAND = 0.20f;
constexpr float MAX_CH3_DEADBAND = 0.40f;

const char* minKeys[4] = {"c1min", "c2min", "c3min", "c4min"};
const char* centerKeys[4] = {"c1ctr", "c2ctr", "c3ctr", "c4ctr"};
const char* maxKeys[4] = {"c1max", "c2max", "c3max", "c4max"};
const char* deadbandKeys[4] = {"c1db", "c2db", "c3db", "c4db"};
const char* invertKeys[4] = {"c1inv", "c2inv", "c3inv", "c4inv"};

float minimumDeadband(uint8_t channelIndex) {
    return channelIndex == 2 ? Config::RADIO_CH3_ZERO_DEADBAND : MIN_DEADBAND;
}

float maximumDeadband(uint8_t channelIndex) {
    return channelIndex == 2 ? MAX_CH3_DEADBAND : MAX_STANDARD_DEADBAND;
}
}

bool RadioCalibration::validateAxis(const AxisCalibration& axis,
                                    uint8_t channelIndex) const {
    if (axis.minUs < Config::RADIO_MIN_VALID_PULSE_US ||
        axis.maxUs > Config::RADIO_MAX_VALID_PULSE_US) {
        return false;
    }

    if (!(axis.minUs + MIN_SIDE_SPAN_US <= axis.centerUs &&
          axis.centerUs + MIN_SIDE_SPAN_US <= axis.maxUs)) {
        return false;
    }

    return axis.deadband >= minimumDeadband(channelIndex) &&
           axis.deadband <= maximumDeadband(channelIndex);
}

bool RadioCalibration::load() {
    // При неудачной загрузке не оставлять готовыми старые параметры.
    ready_ = false;
    centersSet_ = false;
    rangeCapturing_ = false;

    Preferences preferences;
    if (!preferences.begin("radioCal", true)) {
        ready_ = false;
        return false;
    }

    const uint8_t version = preferences.getUChar("version", 0);
    if (version != CALIBRATION_VERSION) {
        preferences.end();
        ready_ = false;
        return false;
    }

    AxisCalibration loaded[CHANNEL_COUNT];
    bool valid = true;

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        loaded[i].minUs = preferences.getUShort(minKeys[i], 0);
        loaded[i].centerUs = preferences.getUShort(centerKeys[i], 0);
        loaded[i].maxUs = preferences.getUShort(maxKeys[i], 0);
        loaded[i].deadband = preferences.getFloat(
            deadbandKeys[i], i == 2 ? Config::RADIO_CH3_ZERO_DEADBAND
                                    : Config::RADIO_DEFAULT_DEADBAND);
        loaded[i].inverted = preferences.getBool(invertKeys[i], false);

        // Старые значения из NVS не должны сужать новую нейтральную зону CH3.
        if (i == 2 && isfinite(loaded[i].deadband) &&
            loaded[i].deadband < minimumDeadband(i)) {
            loaded[i].deadband = minimumDeadband(i);
        }

        if (!validateAxis(loaded[i], i)) {
            valid = false;
        }
    }

    preferences.end();

    if (!valid) {
        ready_ = false;
        return false;
    }

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        axes_[i] = loaded[i];
    }

    ready_ = true;
    centersSet_ = true;
    rangeCapturing_ = false;
    return true;
}

bool RadioCalibration::save() {
    if (!ready_) {
        return false;
    }

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        if (!validateAxis(axes_[i], i)) {
            return false;
        }
    }

    Preferences preferences;
    if (!preferences.begin("radioCal", false)) {
        return false;
    }

    // Маркер версии подтверждает целостность полного набора параметров.
    // Если старый маркер не удалить, частичная перезапись может выглядеть валидной.
    if (preferences.isKey("version") && !preferences.remove("version")) {
        preferences.end();
        return false;
    }

    bool success = true;
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        success &= preferences.putUShort(minKeys[i], axes_[i].minUs) > 0;
        success &= preferences.putUShort(centerKeys[i], axes_[i].centerUs) > 0;
        success &= preferences.putUShort(maxKeys[i], axes_[i].maxUs) > 0;
        success &= preferences.putFloat(deadbandKeys[i], axes_[i].deadband) > 0;
        success &= preferences.putBool(invertKeys[i], axes_[i].inverted) > 0;
    }

    if (success) {
        success = preferences.putUChar("version", CALIBRATION_VERSION) > 0;
    }

    preferences.end();
    return success;
}

bool RadioCalibration::reset() {
    // Сначала очистить NVS; независимо от результата сбросить RAM-состояние.
    bool nvsCleared = false;
    Preferences preferences;
    if (preferences.begin("radioCal", false)) {
        nvsCleared = preferences.clear();
        preferences.end();
    }

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        axes_[i] = AxisCalibration{};
        capturedMin_[i] = 0;
        capturedMax_[i] = 0;
    }
    axes_[2].deadband = Config::RADIO_CH3_ZERO_DEADBAND;

    rangeCapturing_ = false;
    ready_ = false;
    centersSet_ = false;
    return nvsCleared;
}

bool RadioCalibration::setCenters(const uint16_t centers[4]) {
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        if (centers[i] < Config::RADIO_MIN_VALID_PULSE_US ||
            centers[i] > Config::RADIO_MAX_VALID_PULSE_US) {
            return false;
        }
    }

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        axes_[i].centerUs = centers[i];
    }
    // Даже после повторного измерения центра CH3 сохраняет расширенную нейтраль.
    if (!isfinite(axes_[2].deadband) ||
        axes_[2].deadband < Config::RADIO_CH3_ZERO_DEADBAND) {
        axes_[2].deadband = Config::RADIO_CH3_ZERO_DEADBAND;
    }

    ready_ = false;
    centersSet_ = true;
    rangeCapturing_ = false;
    return true;
}

bool RadioCalibration::beginRangeCapture() {
    if (!centersSet_) return false;
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        capturedMin_[i] = UINT16_MAX;
        capturedMax_[i] = 0;
    }
    rangeCapturing_ = true;
    ready_ = false;
    return true;
}

void RadioCalibration::updateRangeCapture(const RadioSnapshot& snapshot) {
    if (!rangeCapturing_) {
        return;
    }

    const RadioChannelReading readings[CHANNEL_COUNT] = {
        snapshot.ch1, snapshot.ch2, snapshot.ch3, snapshot.ch4
    };

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        if (!readings[i].valid) {
            continue;
        }

        const uint16_t value = readings[i].pulseUs;
        if (value < capturedMin_[i]) capturedMin_[i] = value;
        if (value > capturedMax_[i]) capturedMax_[i] = value;
    }
}

bool RadioCalibration::finishRangeCapture() {
    if (!rangeCapturing_) {
        return false;
    }

    rangeCapturing_ = false;

    AxisCalibration candidate[CHANNEL_COUNT];
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        candidate[i] = axes_[i];
        candidate[i].minUs = capturedMin_[i];
        candidate[i].maxUs = capturedMax_[i];

        if (capturedMin_[i] == UINT16_MAX || capturedMax_[i] == 0 ||
            !validateAxis(candidate[i], i)) {
            ready_ = false;
            return false;
        }
    }

    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        axes_[i] = candidate[i];
    }

    ready_ = true;
    return true;
}

bool RadioCalibration::setDeadband(uint8_t channelIndex, float deadband) {
    if (channelIndex >= CHANNEL_COUNT ||
        !isfinite(deadband) ||
        deadband < minimumDeadband(channelIndex) ||
        deadband > maximumDeadband(channelIndex)) {
        return false;
    }

    const float previousDeadband = axes_[channelIndex].deadband;
    axes_[channelIndex].deadband = deadband;
    if (ready_ && !validateAxis(axes_[channelIndex], channelIndex)) {
        // Не оставлять объект с изменённым, но недействительным параметром.
        axes_[channelIndex].deadband = previousDeadband;
        return false;
    }
    return true;
}

bool RadioCalibration::setInverted(uint8_t channelIndex, bool inverted) {
    if (channelIndex >= CHANNEL_COUNT) {
        return false;
    }

    axes_[channelIndex].inverted = inverted;
    return true;
}

bool RadioCalibration::isReady() const {
    return ready_;
}

bool RadioCalibration::hasCenters() const {
    return centersSet_;
}

bool RadioCalibration::isCapturingRange() const {
    return rangeCapturing_;
}

void RadioCalibration::invalidate() {
    // Перед новой процедурой измерения старый профиль не должен снова разрешить привод.
    ready_ = false;
    centersSet_ = false;
    rangeCapturing_ = false;
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        capturedMin_[i] = 0;
        capturedMax_[i] = 0;
    }
}

bool RadioCalibration::isCapturingRange() const {
    return rangeCapturing_;
}

const AxisCalibration& RadioCalibration::getAxis(uint8_t channelIndex) const {
    static const AxisCalibration invalidAxis{};
    return channelIndex < CHANNEL_COUNT ? axes_[channelIndex] : invalidAxis;
}

CalibratedChannel RadioCalibration::normalize(
    uint8_t channelIndex,
    const RadioChannelReading& reading) const {

    CalibratedChannel result;

    if (!ready_ || channelIndex >= CHANNEL_COUNT || !reading.valid) {
        return result;
    }

    const AxisCalibration& axis = axes_[channelIndex];
    if (!validateAxis(axis, channelIndex)) {
        return result;
    }

    const float pulse = static_cast<float>(reading.pulseUs);
    float normalized = 0.0f;

    if (pulse >= axis.centerUs) {
        normalized = (pulse - axis.centerUs) /
                     static_cast<float>(axis.maxUs - axis.centerUs);
    } else {
        normalized = (pulse - axis.centerUs) /
                     static_cast<float>(axis.centerUs - axis.minUs);
    }

    normalized = constrain(normalized, -1.0f, 1.0f);

    const float magnitude = fabsf(normalized);
    if (magnitude <= axis.deadband) {
        normalized = 0.0f;
    } else {
        const float scaledMagnitude =
            (magnitude - axis.deadband) / (1.0f - axis.deadband);
        normalized = normalized < 0.0f ? -scaledMagnitude : scaledMagnitude;
    }

    if (axis.inverted) {
        normalized = -normalized;
    }

    result.value = constrain(normalized, -1.0f, 1.0f);
    result.valid = true;
    return result;
}
