#pragma once

#include <stdint.h>

// Microzone MC8RE-V2: 25-byte SBUS frame, 16 channels × 11 bits.
constexpr uint8_t SBUS_FRAME_LENGTH = 25;

// Isolated frame-loss bits can occur during normal RF operation. Three
// consecutive SBUS frames carrying the flag are treated as sustained loss.
constexpr uint8_t SBUS_FRAME_LOSS_CONFIRM_FRAMES = 3U;

class SbusFrameLossMonitor {
public:
    void update(bool frameLost) {
        if (!frameLost) {
            consecutiveLostFrames_ = 0;
            return;
        }
        if (consecutiveLostFrames_ < SBUS_FRAME_LOSS_CONFIRM_FRAMES) {
            ++consecutiveLostFrames_;
        }
    }

    bool isPersistent() const {
        return consecutiveLostFrames_ >= SBUS_FRAME_LOSS_CONFIRM_FRAMES;
    }

    void reset() {
        consecutiveLostFrames_ = 0;
    }

private:
    uint8_t consecutiveLostFrames_ = 0;
};

struct SbusDecodedFrame {
    uint16_t channels[16];
    uint8_t flags;
    bool frameLost;
    bool failsafe;

    SbusDecodedFrame()
        : channels{0}, flags(0), frameLost(false), failsafe(false) {}
};

// Decode one already-framed logical SBUS packet.
// UART RX polarity is handled by ESP32 UART hardware before frame decoding.
// Convert the receiver-manual SBUS range 200..1800 to the
// existing CH8 equivalent-pulse scale 1000..2000 us. No endpoint calibration.
inline bool sbusChannelToPulseUs(uint16_t raw, uint16_t& pulseUs) {
    if (raw < 200U || raw > 1800U) {
        pulseUs = 0;
        return false;
    }
    constexpr uint32_t INPUT_SPAN = 1600U;
    const uint32_t offset = static_cast<uint32_t>(raw - 200U);
    pulseUs = static_cast<uint16_t>(
        1000U + (offset * 1000U + INPUT_SPAN / 2U) / INPUT_SPAN);
    return true;
}

inline bool decodeSbusFrame(const uint8_t* frame, SbusDecodedFrame& decoded) {
    if (frame == nullptr || frame[0] != 0x0F || frame[24] != 0x00) {
        return false;
    }

    for (uint8_t channel = 0; channel < 16; ++channel) {
        const uint16_t bitOffset = static_cast<uint16_t>(channel) * 11U;
        const uint8_t byteOffset = static_cast<uint8_t>(bitOffset / 8U);
        const uint8_t shift = static_cast<uint8_t>(bitOffset % 8U);

        const uint32_t packed =
            static_cast<uint32_t>(frame[1U + byteOffset]) |
            (static_cast<uint32_t>(frame[2U + byteOffset]) << 8U) |
            (static_cast<uint32_t>(frame[3U + byteOffset]) << 16U);

        decoded.channels[channel] =
            static_cast<uint16_t>((packed >> shift) & 0x07FFU);
    }

    decoded.flags = frame[23];
    decoded.frameLost = (decoded.flags & 0x04U) != 0;
    decoded.failsafe = (decoded.flags & 0x08U) != 0;
    return true;
}
