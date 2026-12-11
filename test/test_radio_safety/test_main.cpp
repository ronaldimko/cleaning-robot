#include <unity.h>
#include "radio_safety.h"
#include "../../src/radio_safety.cpp"

#include <math.h>

void test_startup_requires_valid_calibrated_inputs() {
    RadioSafetySupervisor safety(0.08f, 1500);
    RadioSafetyStatus status = safety.update(0,0,0,0,true,false,0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_VALID_INPUTS),
                      static_cast<int>(status.state));
}

void test_all_neutral_must_be_stable_before_arming() {
    RadioSafetySupervisor safety(0.08f, 1500);
    RadioSafetyStatus status = safety.update(0,0,0,0,true,true,100);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMING_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0,0,0,0,true,true,1599);
    TEST_ASSERT_FALSE(status.armed);

    status = safety.update(0,0,0,0,true,true,1600);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void test_any_non_neutral_channel_prevents_arming() {
    RadioSafetySupervisor safety(0.08f, 1000);
    RadioSafetyStatus status = safety.update(0,0,0,0.2f,true,true,0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));
}

void test_loss_of_any_pwm_channel_disarms_everything() {
    RadioSafetySupervisor safety(0.08f, 100);
    safety.update(0,0,0,0,true,true,0);
    safety.update(0,0,0,0,true,true,100);
    TEST_ASSERT_TRUE(safety.isArmed());

    RadioSafetyStatus status = safety.update(0,0,0,0.0f,false,true,120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::SIGNAL_LOST),
                      static_cast<int>(status.state));
}

void test_recovery_requires_fresh_neutral_hold_again() {
    RadioSafetySupervisor safety(0.08f, 100);
    safety.update(0,0,0,0,true,true,0);
    safety.update(0,0,0,0,true,true,100);
    TEST_ASSERT_TRUE(safety.isArmed());

    RadioSafetyStatus status = safety.update(0,0,0,0,false,true,120);
    TEST_ASSERT_FALSE(status.armed);

    status = safety.update(0,0,0,0,true,true,130);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0,0,0,0,true,true,229);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0,0,0,0,true,true,230);
    TEST_ASSERT_TRUE(status.armed);
}

void test_non_finite_and_out_of_range_values_are_rejected() {
    RadioSafetySupervisor safety;
    RadioSafetyStatus status = safety.update(NAN,0,0,0,true,true,0);
    TEST_ASSERT_FALSE(status.armed);

    status = safety.update(0,0,0,1.1f,true,true,100);
    TEST_ASSERT_FALSE(status.armed);
}

void test_all_channels_participate_in_neutral_check() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0,0.09f,0,0,true,true,0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));
}


void test_stick_movement_does_not_disarm_after_arming() {
    RadioSafetySupervisor safety(0.08f, 100);
    safety.update(0,0,0,0,true,true,0);
    safety.update(0,0,0,0,true,true,100);
    TEST_ASSERT_TRUE(safety.isArmed());

    RadioSafetyStatus status = safety.update(0.5f,0,0,0,true,true,150);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}


void test_valid_non_neutral_inputs_report_wait_for_neutral_after_signal_loss() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0,0,0,0,false,true,0);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::SIGNAL_LOST),
                      static_cast<int>(status.state));

    status = safety.update(0,0,-1.0f,-0.998f,true,true,100);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_TRUE(status.inputsValid);
    TEST_ASSERT_FALSE(status.neutral);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_startup_requires_valid_calibrated_inputs);
    RUN_TEST(test_all_neutral_must_be_stable_before_arming);
    RUN_TEST(test_any_non_neutral_channel_prevents_arming);
    RUN_TEST(test_loss_of_any_pwm_channel_disarms_everything);
    RUN_TEST(test_recovery_requires_fresh_neutral_hold_again);
    RUN_TEST(test_non_finite_and_out_of_range_values_are_rejected);
    RUN_TEST(test_all_channels_participate_in_neutral_check);
    RUN_TEST(test_stick_movement_does_not_disarm_after_arming);
    RUN_TEST(test_valid_non_neutral_inputs_report_wait_for_neutral_after_signal_loss);
    return UNITY_END();
}
