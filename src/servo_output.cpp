#include "servo_output.h"

#include <Arduino.h>
#include "config.h"
#include "pins.h"

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

namespace {
constexpr uint32_t SERVO_FRAME_PERIOD_US = 1000000UL / Config::SERVO_PWM_FREQUENCY_HZ;
}

bool ServoOutput::begin() {
    // Сначала удерживаем PWM-вывод в LOW до настройки LEDC.
    digitalWrite(Pins::SERVO_OUTPUT, LOW);
    pinMode(Pins::SERVO_OUTPUT, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ready_ = ledcAttach(Pins::SERVO_OUTPUT,
                        Config::SERVO_PWM_FREQUENCY_HZ,
                        Config::SERVO_PWM_RESOLUTION_BITS);
#else
    const double pwmFrequency = ledcSetup(
        Config::SERVO_LEDC_CHANNEL,
        Config::SERVO_PWM_FREQUENCY_HZ,
        Config::SERVO_PWM_RESOLUTION_BITS);
    ready_ = pwmFrequency > 0.0;
    if (ready_) {
        ledcAttachPin(Pins::SERVO_OUTPUT, Config::SERVO_LEDC_CHANNEL);
    }
#endif

    if (ready_) {
        center();
    }
    return ready_;
}

void ServoOutput::writePulseUs(uint16_t pulseUs) {
    if (!ready_) {
        return;
    }

    const uint16_t boundedPulse = static_cast<uint16_t>(
        constrain(pulseUs,
                  Config::SERVO_MIN_PULSE_US,
                  Config::SERVO_MAX_PULSE_US));
    // LEDC генерирует PWM аппаратно. Не переписываем регистр на каждом проходе
    // loop(): обновляем его только при фактическом изменении команды.
    if (currentPulseUs_ == boundedPulse) {
        return;
    }
    currentPulseUs_ = boundedPulse;

    constexpr uint32_t DUTY_RANGE =
        (1UL << Config::SERVO_PWM_RESOLUTION_BITS);
    const uint32_t duty =
        (static_cast<uint32_t>(boundedPulse) * DUTY_RANGE +
         SERVO_FRAME_PERIOD_US / 2U) /
        SERVO_FRAME_PERIOD_US;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(Pins::SERVO_OUTPUT, duty);
#else
    ledcWrite(Config::SERVO_LEDC_CHANNEL, duty);
#endif
}

void ServoOutput::update(const RadioChannelReading& channel,
                         bool controlPermitted) {
    // При потере разрешения не отправлять сервоприводу новую команду.
    // LEDC продолжает аппаратно удерживать последний PWM — без скачка в центр.
    if (!controlPermitted || !channel.valid) {
        return;
    }

    const uint16_t inputPulse = static_cast<uint16_t>(
        constrain(channel.pulseUs,
                  Config::RADIO_SPEED_LIMIT_MIN_US,
                  Config::RADIO_SPEED_LIMIT_MAX_US));

    // Подавить небольшие дрожания PWM на входе приёмника.
    if (lastAcceptedInputPulseUs_ != 0 &&
        abs(static_cast<int>(inputPulse) -
            static_cast<int>(lastAcceptedInputPulseUs_)) <
            Config::SERVO_INPUT_DEADBAND_US) {
        return;
    }
    lastAcceptedInputPulseUs_ = inputPulse;

    const uint32_t inputSpan =
        Config::RADIO_SPEED_LIMIT_MAX_US - Config::RADIO_SPEED_LIMIT_MIN_US;
    const uint32_t servoSpan =
        Config::SERVO_MAX_PULSE_US - Config::SERVO_MIN_PULSE_US;

    const uint16_t outputPulse = static_cast<uint16_t>(
        Config::SERVO_MIN_PULSE_US +
        (static_cast<uint32_t>(inputPulse - Config::RADIO_SPEED_LIMIT_MIN_US) *
         servoSpan) / inputSpan);

    writePulseUs(outputPulse);
}

void ServoOutput::center() {
    writePulseUs(Config::SERVO_NEUTRAL_PULSE_US);
}

bool ServoOutput::isReady() const {
    return ready_;
}

uint16_t ServoOutput::currentPulseUs() const {
    return currentPulseUs_;
}
