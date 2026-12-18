#include <unity.h>
#include "brush_control.h"
#include "../../src/brush_control.cpp"

#include <math.h>

void test_neutral_stops_brush() {
    BrushController brush(10.0f, 200, 50);
    BrushCommand cmd = brush.update(0.0f, 0, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
}

void test_brush_gpio_enable_drops_immediately_on_neutral_before_speed_ramp_finishes() {
    BrushController brush(0.8f, 250, 250, 0.01f);
    brush.update(0.0f, 0, true);

    // The software speed ramp still contains a non-zero value while the motor
    // command is returning to neutral; this must not hold the digital ENABLE.
    BrushCommand running = brush.update(1.0f, 1000, true);
    TEST_ASSERT_TRUE(running.valid);
    TEST_ASSERT_TRUE(running.speed > 0.01f);
    TEST_ASSERT_TRUE(brushEnableRequested(running, true, true, 0.01f));

    BrushCommand rampingDown = brush.update(0.0f, 1010, true);
    TEST_ASSERT_TRUE(rampingDown.valid);
    TEST_ASSERT_TRUE(rampingDown.speed > 0.01f);
    TEST_ASSERT_FALSE(brushEnableRequested(rampingDown, true, false, 0.01f));
}

void test_brush_gpio_enable_remains_off_when_radio_is_not_permitted() {
    const BrushCommand active(0.8f, false, BrushState::RUNNING, true);
    TEST_ASSERT_FALSE(brushEnableRequested(active, false, true, 0.01f));
    TEST_ASSERT_FALSE(brushEnableRequested(active, true, false, 0.01f));
    TEST_ASSERT_TRUE(brushEnableRequested(active, true, true, 0.01f));
}

void test_positive_channel_requests_forward_speed() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);
    BrushCommand cmd = brush.update(0.6f, 100, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.6f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::RUNNING), static_cast<int>(cmd.state));
}

void test_negative_channel_requests_reverse_and_speed_magnitude() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);

    BrushCommand cmd = brush.update(-0.7f, 100, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::STOP_DWELL), static_cast<int>(cmd.state));

    cmd = brush.update(-0.7f, 300, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::CONTACT_SETTLE), static_cast<int>(cmd.state));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);

    cmd = brush.update(-0.7f, 350, true);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::IDLE), static_cast<int>(cmd.state));

    cmd = brush.update(-0.7f, 450, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.7f, cmd.speed);
    TEST_ASSERT_TRUE(cmd.reverse);
}

void test_reversal_ramps_to_zero_before_direction_change() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);
    brush.update(0.8f, 100, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.8f, brush.getSpeed());

    BrushCommand cmd = brush.update(-0.5f, 200, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::STOP_DWELL), static_cast<int>(cmd.state));

    cmd = brush.update(-0.5f, 399, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::STOP_DWELL), static_cast<int>(cmd.state));

    cmd = brush.update(-0.5f, 400, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::CONTACT_SETTLE), static_cast<int>(cmd.state));

    cmd = brush.update(-0.5f, 450, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);

    cmd = brush.update(-0.5f, 550, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, cmd.speed);
}

void test_reversal_can_be_cancelled_before_relay_switch() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);
    brush.update(0.8f, 100, true);
    brush.update(-0.5f, 200, true);
    BrushCommand cmd = brush.update(0.5f, 250, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::RUNNING), static_cast<int>(cmd.state));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, cmd.speed);
}

void test_neutral_cancels_pending_reversal() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);
    brush.update(0.8f, 100, true);

    BrushCommand cmd = brush.update(-0.5f, 200, true);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::STOP_DWELL), static_cast<int>(cmd.state));
    TEST_ASSERT_FALSE(cmd.reverse);

    cmd = brush.update(0.0f, 250, true);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::IDLE), static_cast<int>(cmd.state));
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
}

void test_invalid_input_resets_speed_and_marks_command_invalid() {
    BrushController brush(10.0f, 200, 50);
    brush.update(0.0f, 0, true);
    brush.update(0.8f, 100, true);
    BrushCommand cmd = brush.update(0.5f, 200, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
}

void test_non_finite_and_out_of_range_inputs_are_rejected() {
    BrushController brush;
    BrushCommand cmd = brush.update(NAN, 100, true);
    TEST_ASSERT_FALSE(cmd.valid);
    cmd = brush.update(1.2f, 200, true);
    TEST_ASSERT_FALSE(cmd.valid);
}

void test_speed_is_ramped() {
    BrushController brush(1.0f, 200, 50);
    brush.update(0.0f, 0, true);
    BrushCommand cmd = brush.update(1.0f, 100, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, cmd.speed);
    cmd = brush.update(1.0f, 200, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.2f, cmd.speed);
}

void test_brush_reverse_request_requires_neutral_deadband() {
    BrushController brush(10.0f, 200, 50, 0.05f);
    BrushCommand cmd = brush.update(0.04f, 0, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
}


void test_invalid_input_clears_saved_reverse_direction() {
    BrushController brush(10.0f, 100, 50);
    brush.update(0.0f, 0, true);
    BrushCommand cmd = brush.update(-0.7f, 10, true);
    cmd = brush.update(-0.7f, 110, true);
    TEST_ASSERT_TRUE(cmd.reverse);

    cmd = brush.update(-0.7f, 120, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
}

void test_reset_clears_direction_to_match_inactive_ssr3() {
    BrushController brush(10.0f, 100, 50);
    brush.update(0.0f, 0, true);
    BrushCommand cmd = brush.update(-0.7f, 10, true);
    cmd = brush.update(-0.7f, 110, true);
    TEST_ASSERT_TRUE(cmd.reverse);

    brush.reset();
    cmd = brush.update(0.0f, 120, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
}


void test_neutral_after_reverse_disables_ssr3_and_sets_speed_zero() {
    BrushController brush(10.0f, 100, 50);
    brush.update(0.0f, 0, true);

    BrushCommand cmd = brush.update(-0.7f, 100, true);
    cmd = brush.update(-0.7f, 200, true);
    cmd = brush.update(-0.7f, 250, true);
    cmd = brush.update(-0.7f, 350, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.7f, cmd.speed);

    cmd = brush.update(0.0f, 450, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::IDLE), static_cast<int>(cmd.state));
}

void test_neutral_during_reverse_contact_settle_turns_ssr3_off() {
    BrushController brush(10.0f, 100, 100);
    brush.update(0.0f, 0, true);

    BrushCommand cmd = brush.update(-0.5f, 100, true);
    cmd = brush.update(-0.5f, 200, true);
    TEST_ASSERT_TRUE(cmd.reverse);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::CONTACT_SETTLE), static_cast<int>(cmd.state));

    cmd = brush.update(0.0f, 210, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);
    TEST_ASSERT_EQUAL(static_cast<int>(BrushState::IDLE), static_cast<int>(cmd.state));
}

void test_return_to_positive_after_neutral_starts_forward_with_ssr3_off() {
    BrushController brush(10.0f, 100, 50);
    brush.update(0.0f, 0, true);
    BrushCommand cmd = brush.update(-0.6f, 100, true);
    cmd = brush.update(-0.6f, 200, true);
    cmd = brush.update(-0.6f, 250, true);
    cmd = brush.update(-0.6f, 350, true);
    TEST_ASSERT_TRUE(cmd.reverse);

    cmd = brush.update(0.0f, 450, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.speed);

    cmd = brush.update(0.6f, 550, true);
    TEST_ASSERT_FALSE(cmd.reverse);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.6f, cmd.speed);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_neutral_stops_brush);
    RUN_TEST(test_brush_gpio_enable_drops_immediately_on_neutral_before_speed_ramp_finishes);
    RUN_TEST(test_brush_gpio_enable_remains_off_when_radio_is_not_permitted);
    RUN_TEST(test_positive_channel_requests_forward_speed);
    RUN_TEST(test_negative_channel_requests_reverse_and_speed_magnitude);
    RUN_TEST(test_reversal_ramps_to_zero_before_direction_change);
    RUN_TEST(test_reversal_can_be_cancelled_before_relay_switch);
    RUN_TEST(test_neutral_cancels_pending_reversal);
    RUN_TEST(test_invalid_input_resets_speed_and_marks_command_invalid);
    RUN_TEST(test_non_finite_and_out_of_range_inputs_are_rejected);
    RUN_TEST(test_speed_is_ramped);
    RUN_TEST(test_brush_reverse_request_requires_neutral_deadband);
    RUN_TEST(test_invalid_input_clears_saved_reverse_direction);
    RUN_TEST(test_reset_clears_direction_to_match_inactive_ssr3);
    RUN_TEST(test_neutral_after_reverse_disables_ssr3_and_sets_speed_zero);
    RUN_TEST(test_neutral_during_reverse_contact_settle_turns_ssr3_off);
    RUN_TEST(test_return_to_positive_after_neutral_starts_forward_with_ssr3_off);
    return UNITY_END();
}
