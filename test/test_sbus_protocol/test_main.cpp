#include <unity.h>
#include "sbus_protocol.h"

#include <stdint.h>

namespace {
void setChannel(uint8_t* frame, uint8_t channel, uint16_t value) {
    const uint16_t bitOffset = static_cast<uint16_t>(channel) * 11U;
    for (uint8_t bit = 0; bit < 11; ++bit) {
        if ((value & (1U << bit)) == 0) continue;
        const uint16_t destinationBit = bitOffset + bit;
        const uint8_t byteIndex = static_cast<uint8_t>(1U + destinationBit / 8U);
        const uint8_t bitInByte = static_cast<uint8_t>(destinationBit % 8U);
        frame[byteIndex] |= static_cast<uint8_t>(1U << bitInByte);
    }
}

void makeFrame(uint8_t* frame) {
    for (uint8_t i = 0; i < SBUS_FRAME_LENGTH; ++i) frame[i] = 0;
    frame[0] = 0x0F;
    frame[24] = 0x00;
}
}

void test_decode_sbus_channel_8_without_affecting_adjacent_channels() {
    uint8_t raw[SBUS_FRAME_LENGTH];
    makeFrame(raw);
    setChannel(raw, 6, 700);
    setChannel(raw, 7, 1024);
    setChannel(raw, 8, 1300);

    SbusDecodedFrame decoded;
    TEST_ASSERT_TRUE(decodeSbusFrame(raw, decoded));
    TEST_ASSERT_EQUAL_UINT16(700, decoded.channels[6]);
    TEST_ASSERT_EQUAL_UINT16(1024, decoded.channels[7]);
    TEST_ASSERT_EQUAL_UINT16(1300, decoded.channels[8]);
    TEST_ASSERT_FALSE(decoded.frameLost);
    TEST_ASSERT_FALSE(decoded.failsafe);
}

void test_decode_sbus_frame_lost_and_failsafe_flags() {
    uint8_t raw[SBUS_FRAME_LENGTH];
    makeFrame(raw);
    raw[23] = 0x04;
    SbusDecodedFrame decoded;
    TEST_ASSERT_TRUE(decodeSbusFrame(raw, decoded));
    TEST_ASSERT_TRUE(decoded.frameLost);
    TEST_ASSERT_FALSE(decoded.failsafe);

    raw[23] = 0x08;
    TEST_ASSERT_TRUE(decodeSbusFrame(raw, decoded));
    TEST_ASSERT_FALSE(decoded.frameLost);
    TEST_ASSERT_TRUE(decoded.failsafe);
}

void test_reject_invalid_sbus_header_and_footer() {
    uint8_t raw[SBUS_FRAME_LENGTH];
    makeFrame(raw);
    SbusDecodedFrame decoded;

    raw[0] = 0x00;
    TEST_ASSERT_FALSE(decodeSbusFrame(raw, decoded));

    makeFrame(raw);
    raw[24] = 0x04;
    TEST_ASSERT_FALSE(decodeSbusFrame(raw, decoded));
}

void test_convert_sbus_channel_8_to_speed_limit_scale() {
    uint16_t pulseUs = 0;
    TEST_ASSERT_TRUE(sbusChannelToPulseUs(200, pulseUs));
    TEST_ASSERT_EQUAL_UINT16(1000, pulseUs);
    TEST_ASSERT_TRUE(sbusChannelToPulseUs(1000, pulseUs));
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUs);
    TEST_ASSERT_TRUE(sbusChannelToPulseUs(1800, pulseUs));
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs);
    TEST_ASSERT_FALSE(sbusChannelToPulseUs(199, pulseUs));
    TEST_ASSERT_EQUAL_UINT16(0, pulseUs);
    TEST_ASSERT_FALSE(sbusChannelToPulseUs(1801, pulseUs));
}

void test_sbus_frame_loss_monitor_filters_single_and_double_lost_frames() {
    SbusFrameLossMonitor monitor;
    monitor.update(true);
    TEST_ASSERT_FALSE(monitor.isPersistent());
    monitor.update(true);
    TEST_ASSERT_FALSE(monitor.isPersistent());
    monitor.update(true);
    TEST_ASSERT_TRUE(monitor.isPersistent());

    monitor.update(false);
    TEST_ASSERT_FALSE(monitor.isPersistent());
    monitor.update(true);
    TEST_ASSERT_FALSE(monitor.isPersistent());
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_decode_sbus_channel_8_without_affecting_adjacent_channels);
    RUN_TEST(test_decode_sbus_frame_lost_and_failsafe_flags);
    RUN_TEST(test_reject_invalid_sbus_header_and_footer);
    RUN_TEST(test_convert_sbus_channel_8_to_speed_limit_scale);
    RUN_TEST(test_sbus_frame_loss_monitor_filters_single_and_double_lost_frames);
    return UNITY_END();
}
