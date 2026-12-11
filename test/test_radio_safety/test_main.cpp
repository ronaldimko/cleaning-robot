#include <unity.h>
#include "radio_safety.h"
#include "../../src/radio_safety.cpp"

#include <math.h>

void test_startup_waits_for_valid_inputs_and_neutral_hold() {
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

    // Valid but non-neutral sticks must not arm the system.
    status = safety.update(0.0f, 0.4f, 0.0f, 0.0f, true, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 130);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMING_NEUTRAL),
                      static_cast<int>(status.state));
    status = safety.update(0, 0, 0, 0, true, true, 379);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 380);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void test_first_start_never_arms_with_non_neutral_inputs() {
    RadioSafetySupervisor safety(0.08f, 250);
    RadioSafetyStatus status = safety.update(0.0f, 0.5f, -0.3f, 0.2f,
                                             true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_FALSE(status.neutral);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));
}

void test_signal_loss_disarms_everything() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0, 0, 0, 0, false, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::SIGNAL_LOST),
                      static_cast<int>(status.state));
}

void test_recovery_after_signal_loss_requires_neutral_hold() {
    RadioSafetySupervisor safety(0.08f, 100);
    safety.update(0, 0, 0, 0, true, true, 0);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0, 0, 0, 0, false, true, 120);
    TEST_ASSERT_FALSE(status.armed);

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
    safety.update(0, 0, 0, 0, true, true, 0);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(status.armed);

    safety.reset();
    status = safety.update(0.0f, 0.5f, 0.0f, 0.0f, true, true, 110);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 219);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 220);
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

void test_all_channels_participate_in_startup_neutral_check() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0.09f, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 10);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 109);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 110);
    TEST_ASSERT_TRUE(status.armed);
}

void test_stick_movement_does_not_disarm_after_arming() {
    RadioSafetySupervisor safety(0.08f, 100);
    safety.update(0, 0, 0, 0, true, true, 0);
    safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(safety.isArmed());

    RadioSafetyStatus status = safety.update(0.5f, 0, 0, 0,
                                             true, true, 150);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_startup_waits_for_valid_inputs_and_neutral_hold);
    RUN_TEST(test_first_start_never_arms_with_non_neutral_inputs);
    RUN_TEST(test_signal_loss_disarms_everything);
    RUN_TEST(test_recovery_after_signal_loss_requires_neutral_hold);
    RUN_TEST(test_manual_reset_requires_neutral_before_rearming);
    RUN_TEST(test_non_finite_and_out_of_range_values_are_rejected);
    RUN_TEST(test_all_channels_participate_in_startup_neutral_check);
    RUN_TEST(test_stick_movement_does_not_disarm_after_arming);
    return UNITY_END();
}
