#include "radio_input.h"

#include "config.h"
#include "pins.h"
#include "driver/gpio.h"
#include <HardwareSerial.h>

namespace {
constexpr uint8_t CAPTURE_CHANNEL_COUNT = 5;
constexpr uint32_t SBUS_INTERBYTE_TIMEOUT_US = 5000UL;
constexpr uint32_t SBUS_POLARITY_RETRY_INTERVAL_US = 500000UL;
constexpr uint16_t SBUS_CHANNEL_MIN = 200;
constexpr uint16_t SBUS_CHANNEL_MAX = 1800;

HardwareSerial sbusSerial(2);

// Порядок PWM capture: CH1, CH2, CH3, CH4, CH7.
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
    // GPIO34/35/36 — входы без внутренних подтягивающих резисторов.
    // В ISR используем switch, а не чтение массива из flash-памяти.
    switch (channel) {
        case 0: return Pins::RADIO_CH1_STEERING;
        case 1: return Pins::RADIO_CH2_THROTTLE;
        case 2: return Pins::RADIO_CH3_BRUSH;
        case 3: return Pins::RADIO_CH4_ACTUATOR;
        case 4: return Pins::RADIO_CH7_SERVO;
        default: return Pins::RADIO_CH7_SERVO;
    }
}

const uint8_t channelPins[CAPTURE_CHANNEL_COUNT] = {
    Pins::RADIO_CH1_STEERING,
    Pins::RADIO_CH2_THROTTLE,
    Pins::RADIO_CH3_BRUSH,
    Pins::RADIO_CH4_ACTUATOR,
    Pins::RADIO_CH7_SERVO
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

    // GPIO34/35/36 — входы PWM; GPIO39 используется как UART2 RX для SBUS.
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

    // MC8RE-V2 предоставляет семь PWM-выходов и один SBUS-порт.
    // Перебираем обе полярности встроенным инвертором UART RX: это принимает
    // как прямой инвертированный SBUS, так и сигнал после внешнего инвертора.
    sbusSerial.begin(100000, SERIAL_8E2, Pins::RADIO_SBUS_RX, -1);
    sbusRxInverted_ = true;
    sbusSerial.setRxInvert(sbusRxInverted_);
    sbusLastPolarityChangeUs_ = static_cast<uint32_t>(micros());
    sbusBufferLength_ = 0;
    sbusLastByteTimeUs_ = 0;
    sbusLastFrameTimeUs_ = 0;
    sbusChannel8Raw_ = 0;
    sbusHasFrame_ = false;
    sbusFailsafe_ = true;
    sbusFrameLost_ = true;
    sbusFrameLossMonitor_.reset();

    begun_ = true;
}

void RadioInput::pollSbus() {
    const uint32_t pollStartUs = static_cast<uint32_t>(micros());
    const bool frameTimedOut = !sbusHasFrame_ ||
        pollStartUs - sbusLastFrameTimeUs_ > SBUS_POLARITY_RETRY_INTERVAL_US;
    if (frameTimedOut &&
        pollStartUs - sbusLastPolarityChangeUs_ > SBUS_POLARITY_RETRY_INTERVAL_US) {
        sbusRxInverted_ = !sbusRxInverted_;
        sbusSerial.setRxInvert(sbusRxInverted_);
        sbusBufferLength_ = 0;
        sbusLastByteTimeUs_ = 0;
        while (sbusSerial.available() > 0) {
            sbusSerial.read();
        }
        sbusLastPolarityChangeUs_ = pollStartUs;
    }

    while (sbusSerial.available() > 0) {
        const uint8_t value = static_cast<uint8_t>(sbusSerial.read());
        const uint32_t nowUs = static_cast<uint32_t>(micros());

        if (sbusBufferLength_ > 0 &&
            nowUs - sbusLastByteTimeUs_ > SBUS_INTERBYTE_TIMEOUT_US) {
            sbusBufferLength_ = 0;
        }
        sbusLastByteTimeUs_ = nowUs;

        if (sbusBufferLength_ == 0) {
            if (value != 0x0F) {
                continue;
            }
            sbusBuffer_[0] = value;
            sbusBufferLength_ = 1;
            continue;
        }

        sbusBuffer_[sbusBufferLength_++] = value;
        if (sbusBufferLength_ < SBUS_FRAME_LENGTH) {
            continue;
        }

        SbusDecodedFrame decoded;
        if (decodeSbusFrame(sbusBuffer_, decoded)) {
            sbusChannel8Raw_ = decoded.channels[7];
            sbusFailsafe_ = decoded.failsafe;
            sbusFrameLost_ = decoded.frameLost;
            sbusFrameLossMonitor_.update(decoded.frameLost);
            sbusLastFrameTimeUs_ = nowUs;
            sbusHasFrame_ = true;
        }

        sbusBufferLength_ = 0;
    }
}

RadioSnapshot RadioInput::read() {
    if (!begun_) {
        return RadioSnapshot{};
    }

    pollSbus();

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
    // MC8RE-V2 factory RF-loss fallback: physical CH3 outputs 900 us.
    // Mark this PWM invalid so every safety consumer rejects it.
    snapshot.ch3ReceiverFailsafe = snapshot.ch3.valid &&
        RadioFailsafe::isCh3FailsafePulse(snapshot.ch3.pulseUs);
    snapshot.ch3PulseOutOfRange = snapshot.ch3.valid &&
        !RadioFailsafe::isCh3OperatingPulse(snapshot.ch3.pulseUs);
    if (snapshot.ch3ReceiverFailsafe || snapshot.ch3PulseOutOfRange) {
        snapshot.ch3.valid = false;
    }
    snapshot.ch4 = makeReading(pulseWidths[3], lastPulseTimes[3],
                               hasPulses[3], nowUs);
    snapshot.ch7 = makeReading(pulseWidths[4], lastPulseTimes[4],
                               hasPulses[4], nowUs);

    // CH8 — восьмой аналоговый канал SBUS (индекс 7), а не отдельный PWM.
    // Диапазон 200..1800 из руководства MC8RE-V2 переводим в 1000..2000 мкс,
    // чтобы использовать существующий регулятор CH8 без MIN/CENTER/MAX-калибровки.
    RadioChannelReading ch8;
    if (sbusHasFrame_) {
        const uint32_t ageUs = nowUs - sbusLastFrameTimeUs_;
        ch8.ageMs = ageUs / 1000U;

        const bool rawInRange =
            sbusChannelToPulseUs(sbusChannel8Raw_, ch8.pulseUs);

        const bool fresh =
            ageUs <= Config::RADIO_SIGNAL_TIMEOUT_MS * 1000UL;
        ch8.valid = fresh && rawInRange && !sbusFailsafe_;
    }
    snapshot.ch8 = ch8;

    // Expose the receiver's explicit failsafe flag independently of CH8 validity.
    // A missing/stale SBUS stream is not treated as confirmed failsafe here.
    const bool freshSbusFrame = sbusHasFrame_ &&
        (nowUs - sbusLastFrameTimeUs_ <= Config::RADIO_SIGNAL_TIMEOUT_MS * 1000UL);
    snapshot.sbusFrameFresh = freshSbusFrame;
    snapshot.sbusFailsafe = freshSbusFrame && sbusFailsafe_;
    snapshot.sbusFrameLost = freshSbusFrame && sbusFrameLost_;
    snapshot.sbusPersistentFrameLoss =
        freshSbusFrame && sbusFrameLossMonitor_.isPersistent();

    // CH7 передаётся на ServoOutput и веб-диагностику; CH8 ограничивает напряжение DAC гусениц.
    snapshot.allChannelsValid = snapshot.calibrationInputsValid();

    return snapshot;
}

