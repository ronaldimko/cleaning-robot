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

void test_mc8re_ch3_failsafe_pulse_is_detected_precisely() {
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3FailsafePulse(900));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3FailsafePulse(890));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3FailsafePulse(910));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3FailsafePulse(880));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3FailsafePulse(920));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3FailsafePulse(1000));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3FailsafePulse(1500));
}

void test_mc8re_ch3_operational_range_is_strict() {
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3OperatingPulse(0));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3OperatingPulse(900));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3OperatingPulse(949));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3OperatingPulse(950));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3OperatingPulse(1000));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3OperatingPulse(1500));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3OperatingPulse(2000));
    TEST_ASSERT_TRUE(RadioFailsafe::isCh3OperatingPulse(2050));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3OperatingPulse(2051));
    TEST_ASSERT_FALSE(RadioFailsafe::isCh3OperatingPulse(2120));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_center_calibration_requires_only_channels_one_to_four);
    RUN_TEST(test_invalid_primary_channel_blocks_center_calibration);
    RUN_TEST(test_mc8re_ch3_failsafe_pulse_is_detected_precisely);
    RUN_TEST(test_mc8re_ch3_operational_range_is_strict);
    return UNITY_END();
}
