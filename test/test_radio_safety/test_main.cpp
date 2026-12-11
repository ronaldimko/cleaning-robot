#include <unity.h>
#include "radio_safety.h"
#include "../../src/radio_safety.cpp"

#include <math.h>

void test_startup_waits_for_calibration_and_all_pwm_then_arms_immediately() {
    RadioSafetySupervisor safety(0.08f, 250);
    RadioSafetyStatus status = safety.update(0.0f, 0.4f, 0.0f, 0.0f,
                                             true, false, 0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_VALID_INPUTS),
                      static_cast<int>(status.state));

    status = safety.update(0.0f, 0.4f, 0.0f, 0.0f, false, true, 100);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_VALID_INPUTS),
                      static_cast<int>(status.state));

    // Первый ARM не ждёт нейтральной выдержки: нужны готовая калибровка и PWM CH1-CH4.
    status = safety.update(0.0f, 0.4f, 0.0f, 0.0f, true, true, 120);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_FALSE(status.neutral);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void test_first_start_arms_on_first_valid_pwm_even_when_controls_are_moved() {
    RadioSafetySupervisor safety(0.08f, 250);
    RadioSafetyStatus status = safety.update(0.0f, 0.5f, -0.3f, 0.2f,
                                             true, true, 0);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_FALSE(status.neutral);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void test_signal_loss_disarms_and_recovery_requires_neutral_hold() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0.0f, 0.5f, 0.0f, 0.0f,
                                             true, true, 0);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0, 0, 0, 0, false, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::SIGNAL_LOST),
                      static_cast<int>(status.state));

    status = safety.update(0.0f, 0.5f, 0.0f, 0.0f, true, true, 130);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 140);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 239);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 240);
    TEST_ASSERT_TRUE(status.armed);
}

void test_manual_reset_requires_neutral_before_rearming() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0.0f, 0.5f, 0.0f, 0.0f,
                                             true, true, 0);
    TEST_ASSERT_TRUE(status.armed);

    safety.reset();
    status = safety.update(0.0f, 0.5f, 0.0f, 0.0f, true, true, 10);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 20);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 119);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 120);
    TEST_ASSERT_TRUE(status.armed);
}

void test_non_finite_and_out_of_range_values_are_rejected() {
    RadioSafetySupervisor safety;
    RadioSafetyStatus status = safety.update(NAN, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_VALID_INPUTS),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 1.1f, true, true, 100);
    TEST_ASSERT_FALSE(status.armed);
}

void test_all_channels_participate_in_neutral_check_after_signal_loss() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0, 0, 0, 0, false, true, 10);
    TEST_ASSERT_FALSE(status.armed);

    // Любой канал вне нейтрали блокирует повторный ARM.
    status = safety.update(0, 0.09f, 0, 0, true, true, 20);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 30);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 129);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 130);
    TEST_ASSERT_TRUE(status.armed);
}

void test_stick_movement_does_not_disarm_after_arming() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0.5f, 0, 0, 0, true, true, 50);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_startup_waits_for_calibration_and_all_pwm_then_arms_immediately);
    RUN_TEST(test_first_start_arms_on_first_valid_pwm_even_when_controls_are_moved);
    RUN_TEST(test_signal_loss_disarms_and_recovery_requires_neutral_hold);
    RUN_TEST(test_manual_reset_requires_neutral_before_rearming);
    RUN_TEST(test_non_finite_and_out_of_range_values_are_rejected);
    RUN_TEST(test_all_channels_participate_in_neutral_check_after_signal_loss);
    RUN_TEST(test_stick_movement_does_not_disarm_after_arming);
    return UNITY_END();
}
