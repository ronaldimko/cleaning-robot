#include <unity.h>
#include "radio_input.h"

void test_center_calibration_requires_only_channels_one_to_four() {
    RadioSnapshot snapshot{};
    snapshot.ch1.valid = true;
    snapshot.ch2.valid = true;
    snapshot.ch3.valid = true;
    snapshot.ch4.valid = true;
    snapshot.ch7.valid = false;
    snapshot.ch8.valid = false;

    TEST_ASSERT_TRUE(snapshot.calibrationInputsValid());
}

void test_invalid_primary_channel_blocks_center_calibration() {
    RadioSnapshot snapshot{};
    snapshot.ch1.valid = true;
    snapshot.ch2.valid = true;
    snapshot.ch3.valid = false;
    snapshot.ch4.valid = true;
    snapshot.ch7.valid = true;
    snapshot.ch8.valid = true;

    TEST_ASSERT_FALSE(snapshot.calibrationInputsValid());
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_center_calibration_requires_only_channels_one_to_four);
    RUN_TEST(test_invalid_primary_channel_blocks_center_calibration);
    return UNITY_END();
}
