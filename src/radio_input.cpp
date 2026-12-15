#include "radio_input.h"

#include "config.h"
#include "pins.h"
#include "driver/gpio.h"

namespace {
constexpr uint8_t CAPTURE_CHANNEL_COUNT = 6;

// Порядок: CH1, CH2, CH3, CH4, CH7, CH8.
struct CaptureState {
    volatile uint32_t riseTimeUs = 0;
    volatile uint32_t lastPulseTimeUs = 0;
    volatile uint16_t pulseWidthUs = 0;
    volatile bool waitingForFall = false;
    volatile bool hasPulse = false;
};

CaptureState captures[CAPTURE_CHANNEL_COUNT];
portMUX_TYPE captureMux = portMUX_INITIALIZER_UNLOCKED;

uint8_t IRAM_ATTR channelPinForIsr(uint8_t channel) {
    // GPIO36 и GPIO39 — входы без внутренних подтягивающих резисторов.
    // В ISR используем switch, а не чтение массива из flash-памяти.
    switch (channel) {
        case 0: return Pins::RADIO_CH1_STEERING;
        case 1: return Pins::RADIO_CH2_THROTTLE;
        case 2: return Pins::RADIO_CH3_BRUSH;
        case 3: return Pins::RADIO_CH4_ACTUATOR;
        case 4: return Pins::RADIO_CH7_SERVO;
        default: return Pins::RADIO_CH8_SPEED_LIMIT;
    }
}

const uint8_t channelPins[CAPTURE_CHANNEL_COUNT] = {
    Pins::RADIO_CH1_STEERING,
    Pins::RADIO_CH2_THROTTLE,
    Pins::RADIO_CH3_BRUSH,
    Pins::RADIO_CH4_ACTUATOR,
    Pins::RADIO_CH7_SERVO,
    Pins::RADIO_CH8_SPEED_LIMIT
};

// Обработчик CHANGE: фиксирует ширину импульса между фронтами HIGH и LOW.
void IRAM_ATTR captureEdge(uint8_t channel) {
    const uint32_t nowUs = static_cast<uint32_t>(micros());
    const int level = gpio_get_level(
        static_cast<gpio_num_t>(channelPinForIsr(channel)));

    portENTER_CRITICAL_ISR(&captureMux);

    if (level != 0) {
        captures[channel].riseTimeUs = nowUs;
        captures[channel].waitingForFall = true;
    } else if (captures[channel].waitingForFall) {
        const uint32_t widthUs = nowUs - captures[channel].riseTimeUs;
        captures[channel].waitingForFall = false;

        if (widthUs <= UINT16_MAX) {
            captures[channel].pulseWidthUs = static_cast<uint16_t>(widthUs);
            captures[channel].lastPulseTimeUs = nowUs;
            captures[channel].hasPulse = true;
        }
    }

    portEXIT_CRITICAL_ISR(&captureMux);
}

void IRAM_ATTR onCh1Edge() { captureEdge(0); }
void IRAM_ATTR onCh2Edge() { captureEdge(1); }
void IRAM_ATTR onCh3Edge() { captureEdge(2); }
void IRAM_ATTR onCh4Edge() { captureEdge(3); }
void IRAM_ATTR onCh7Edge() { captureEdge(4); }
void IRAM_ATTR onCh8Edge() { captureEdge(5); }

void resetCaptures() {
    portENTER_CRITICAL(&captureMux);

    for (uint8_t i = 0; i < CAPTURE_CHANNEL_COUNT; ++i) {
        captures[i].riseTimeUs = 0;
        captures[i].lastPulseTimeUs = 0;
        captures[i].pulseWidthUs = 0;
        captures[i].waitingForFall = false;
        captures[i].hasPulse = false;
    }

    portEXIT_CRITICAL(&captureMux);
}

// Преобразует захваченный импульс в reading и проверяет свежесть/ширину.
RadioChannelReading makeReading(uint16_t pulseUs,
                                uint32_t lastPulseTimeUs,
                                bool hasPulse,
                                uint32_t nowUs) {
    RadioChannelReading result;

    if (!hasPulse) {
        return result;
    }

    const uint32_t ageUs = nowUs - lastPulseTimeUs;
    result.ageMs = ageUs / 1000U;
    result.pulseUs = pulseUs;

    const bool fresh =
        ageUs <= Config::RADIO_SIGNAL_TIMEOUT_MS * 1000UL;
    const bool plausibleWidth =
        pulseUs >= Config::RADIO_MIN_VALID_PULSE_US &&
        pulseUs <= Config::RADIO_MAX_VALID_PULSE_US;

    result.valid = fresh && plausibleWidth;
    return result;
}
} // namespace

void RadioInput::begin() {
    if (begun_) {
        return;
    }

    resetCaptures();

    // GPIO34/35/36/39 — входы без внутренних подтягивающих резисторов.
    for (uint8_t pin : channelPins) {
        pinMode(pin, INPUT);
    }

    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH1_STEERING),
                    onCh1Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH2_THROTTLE),
                    onCh2Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH3_BRUSH),
                    onCh3Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH4_ACTUATOR),
                    onCh4Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH7_SERVO),
                    onCh7Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::RADIO_CH8_SPEED_LIMIT),
                    onCh8Edge, CHANGE);

    begun_ = true;
}

RadioSnapshot RadioInput::read() const {
    uint16_t pulseWidths[CAPTURE_CHANNEL_COUNT];
    uint32_t lastPulseTimes[CAPTURE_CHANNEL_COUNT];
    bool hasPulses[CAPTURE_CHANNEL_COUNT];

    // Скопировать volatile-переменные согласованно, пока ISR заблокированы.
    portENTER_CRITICAL(&captureMux);

    for (uint8_t i = 0; i < CAPTURE_CHANNEL_COUNT; ++i) {
        pulseWidths[i] = captures[i].pulseWidthUs;
        lastPulseTimes[i] = captures[i].lastPulseTimeUs;
        hasPulses[i] = captures[i].hasPulse;
    }

    portEXIT_CRITICAL(&captureMux);

    const uint32_t nowUs = static_cast<uint32_t>(micros());

    RadioSnapshot snapshot;
    snapshot.ch1 = makeReading(pulseWidths[0], lastPulseTimes[0],
                               hasPulses[0], nowUs);
    snapshot.ch2 = makeReading(pulseWidths[1], lastPulseTimes[1],
                               hasPulses[1], nowUs);
    snapshot.ch3 = makeReading(pulseWidths[2], lastPulseTimes[2],
                               hasPulses[2], nowUs);
    snapshot.ch4 = makeReading(pulseWidths[3], lastPulseTimes[3],
                               hasPulses[3], nowUs);
    snapshot.ch7 = makeReading(pulseWidths[4], lastPulseTimes[4],
                               hasPulses[4], nowUs);
    snapshot.ch8 = makeReading(pulseWidths[5], lastPulseTimes[5],
                               hasPulses[5], nowUs);

    // Потеря любого из шести используемых PWM-каналов запрещает управление.
    snapshot.allChannelsValid =
        snapshot.ch1.valid && snapshot.ch2.valid &&
        snapshot.ch3.valid && snapshot.ch4.valid &&
        snapshot.ch7.valid && snapshot.ch8.valid;

    return snapshot;
}
