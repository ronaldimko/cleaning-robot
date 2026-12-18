#include <unity.h>
#include "radio_safety.h"
#include "../../src/radio_safety.cpp"

#include <math.h>

void test_startup_waits_for_calibration_all_pwm_and_neutral_hold() {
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

    // При отклонённом CH2 первый запуск не должен разрешать движение.
    status = safety.update(0.0f, 0.4f, 0.0f, 0.0f, true, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 200);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMING_NEUTRAL),
                      static_cast<int>(status.state));
    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 449);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 450);
    TEST_ASSERT_TRUE(status.armed);
}

void test_first_start_with_controls_moved_requires_neutral() {
    RadioSafetySupervisor safety(0.08f, 250);
    RadioSafetyStatus status = safety.update(0.0f, 0.5f, -0.3f, 0.2f,
                                             true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_FALSE(status.neutral);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 100);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 349);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0.0f, 0.0f, 0.0f, 0.0f, true, true, 350);
    TEST_ASSERT_TRUE(status.armed);
}

void test_signal_loss_disarms_and_recovery_requires_neutral_hold() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 100);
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
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 100);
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

void test_all_four_controls_participate_in_neutral_check_after_signal_loss() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0, 0, 0, 0, false, true, 110);
    TEST_ASSERT_FALSE(status.armed);

    // Любой откалиброванный канал вне нейтрали блокирует повторный ARM.
    status = safety.update(0, 0.09f, 0, 0, true, true, 120);
    TEST_ASSERT_FALSE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::WAIT_FOR_NEUTRAL),
                      static_cast<int>(status.state));

    status = safety.update(0, 0, 0, 0, true, true, 130);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 229);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 230);
    TEST_ASSERT_TRUE(status.armed);
}

void test_stick_movement_does_not_disarm_after_arming() {
    RadioSafetySupervisor safety(0.08f, 100);
    RadioSafetyStatus status = safety.update(0, 0, 0, 0, true, true, 0);
    TEST_ASSERT_FALSE(status.armed);
    status = safety.update(0, 0, 0, 0, true, true, 100);
    TEST_ASSERT_TRUE(status.armed);

    status = safety.update(0.5f, 0, 0, 0, true, true, 150);
    TEST_ASSERT_TRUE(status.armed);
    TEST_ASSERT_EQUAL(static_cast<int>(RadioSafetyState::ARMED),
                      static_cast<int>(status.state));
}

void test_brush_gate_starts_inhibited_until_neutral_is_stable() {
    BrushRadioSafetyGate gate(0.08f, 250);

    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 0));
    TEST_ASSERT_TRUE(gate.isInhibited());
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 249));
    TEST_ASSERT_TRUE(gate.update(true, false, true, 0.0f, 250));
    TEST_ASSERT_FALSE(gate.isInhibited());
}

void test_single_sbus_frame_loss_immediately_stops_brush_and_requires_neutral_to_recover() {
    BrushRadioSafetyGate gate(0.08f, 250);
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 0));
    TEST_ASSERT_TRUE(gate.update(true, false, true, 0.0f, 250));

    TEST_ASSERT_FALSE(gate.update(true, true, true, 0.7f, 300));
    TEST_ASSERT_TRUE(gate.isInhibited());

    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.7f, 400));
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 500));
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 749));
    TEST_ASSERT_TRUE(gate.update(true, false, true, 0.0f, 750));
    TEST_ASSERT_FALSE(gate.isInhibited());
}

void test_brush_gate_latches_on_stale_link_or_invalid_ch3() {
    BrushRadioSafetyGate gate(0.08f, 100);
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 0));
    TEST_ASSERT_TRUE(gate.update(true, false, true, 0.0f, 100));

    TEST_ASSERT_FALSE(gate.update(false, false, true, 0.0f, 110));
    TEST_ASSERT_TRUE(gate.isInhibited());
    TEST_ASSERT_FALSE(gate.update(true, false, false, 0.0f, 120));
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.5f, 130));
    TEST_ASSERT_FALSE(gate.update(true, false, true, 0.0f, 140));
    TEST_ASSERT_TRUE(gate.update(true, false, true, 0.0f, 240));
    TEST_ASSERT_FALSE(gate.isInhibited());
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_startup_waits_for_calibration_all_pwm_and_neutral_hold);
    RUN_TEST(test_first_start_with_controls_moved_requires_neutral);
    RUN_TEST(test_signal_loss_disarms_and_recovery_requires_neutral_hold);
    RUN_TEST(test_manual_reset_requires_neutral_before_rearming);
    RUN_TEST(test_non_finite_and_out_of_range_values_are_rejected);
    RUN_TEST(test_all_four_controls_participate_in_neutral_check_after_signal_loss);
    RUN_TEST(test_stick_movement_does_not_disarm_after_arming);
    RUN_TEST(test_brush_gate_starts_inhibited_until_neutral_is_stable);
    RUN_TEST(test_single_sbus_frame_loss_immediately_stops_brush_and_requires_neutral_to_recover);
    RUN_TEST(test_brush_gate_latches_on_stale_link_or_invalid_ch3);
    return UNITY_END();
}
