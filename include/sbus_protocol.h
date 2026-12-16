#pragma once

#include <stdint.h>

// Microzone MC8RE-V2: 25-byte SBUS frame, 16 channels × 11 bits.
constexpr uint8_t SBUS_FRAME_LENGTH = 25;

struct SbusDecodedFrame {
    uint16_t channels[16];
    uint8_t flags;
    bool frameLost;
    bool failsafe;

    SbusDecodedFrame()
        : channels{0}, flags(0), frameLost(false), failsafe(false) {}
};

// Decode one already-framed logical SBUS packet.
// Electrical inversion must be handled in hardware before UART RX.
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
