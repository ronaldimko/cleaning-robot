#include <unity.h>
#include "actuator_control.h"
#include "../../src/actuator_control.cpp"

#include <math.h>

void test_neutral_keeps_both_pwm_outputs_zero() {
    ActuatorController controller(10.0f, 100);
    const ActuatorCommand cmd =
        controller.update(0.0f, 0, true, true, false, false);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_FALSE(cmd.enable);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::STOPPED),
                      static_cast<int>(cmd.state));
}

void test_positive_ch4_requests_extension_only() {
    ActuatorController controller(10.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    const ActuatorCommand cmd =
        controller.update(0.6f, 100, true, true, false, false);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_TRUE(cmd.enable);
    TEST_ASSERT_EQUAL_INT(1, cmd.direction);
    TEST_ASSERT_TRUE(cmd.rpwm > 0);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::EXTENDING),
                      static_cast<int>(cmd.state));
}

void test_negative_ch4_requests_retraction_only() {
    ActuatorController controller(10.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    const ActuatorCommand cmd =
        controller.update(-0.6f, 100, true, true, false, false);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_EQUAL_INT(-1, cmd.direction);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_TRUE(cmd.lpwm > 0);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::RETRACTING),
                      static_cast<int>(cmd.state));
}

void test_both_bridge_inputs_are_never_active_together() {
    ActuatorController controller(10.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    ActuatorCommand cmd =
        controller.update(1.0f, 100, true, true, false, false);
    TEST_ASSERT_FALSE(cmd.rpwm > 0 && cmd.lpwm > 0);
    cmd = controller.update(-1.0f, 200, true, true, false, false);
    TEST_ASSERT_FALSE(cmd.rpwm > 0 && cmd.lpwm > 0);
}

void test_invalid_radio_signal_stops_immediately() {
    ActuatorController controller(1.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    controller.update(0.8f, 100, true, true, false, false);
    const ActuatorCommand cmd =
        controller.update(0.8f, 150, false, true, false, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_FALSE(cmd.enable);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::BLOCKED_SIGNAL),
                      static_cast<int>(cmd.state));
}

void test_missing_limit_configuration_blocks_motion() {
    ActuatorController controller;
    const ActuatorCommand cmd =
        controller.update(0.8f, 100, true, false, false, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::BLOCKED_LIMITS_NOT_CONFIGURED),
                      static_cast<int>(cmd.state));
}

void test_extension_limit_blocks_motion_into_limit() {
    ActuatorController controller;
    const ActuatorCommand cmd =
        controller.update(0.8f, 100, true, true, true, false);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::BLOCKED_LIMIT),
                      static_cast<int>(cmd.state));
}

void test_retraction_away_from_extension_limit_is_allowed() {
    ActuatorController controller(10.0f, 100);
    controller.update(0.0f, 0, true, true, true, false);
    const ActuatorCommand cmd =
        controller.update(-0.5f, 100, true, true, true, false);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_TRUE(cmd.lpwm > 0);
}

void test_both_limits_active_raise_fault_and_stop() {
    ActuatorController controller;
    const ActuatorCommand cmd =
        controller.update(0.5f, 100, true, true, true, true);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::FAULT_BOTH_LIMITS),
                      static_cast<int>(cmd.state));
}

void test_direction_change_has_zero_output_deadtime() {
    ActuatorController controller(10.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    ActuatorCommand cmd =
        controller.update(0.8f, 100, true, true, false, false);
    TEST_ASSERT_TRUE(cmd.rpwm > 0);

    cmd = controller.update(-0.6f, 200, true, true, false, false);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::DIRECTION_DEADTIME),
                      static_cast<int>(cmd.state));
    TEST_ASSERT_EQUAL_INT(0, cmd.direction);

    cmd = controller.update(-0.6f, 299, true, true, false, false);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);

    cmd = controller.update(-0.6f, 300, true, true, false, false);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);

    cmd = controller.update(-0.6f, 400, true, true, false, false);
    TEST_ASSERT_EQUAL_INT(-1, cmd.direction);
    TEST_ASSERT_TRUE(cmd.lpwm > 0);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
}

void test_speed_command_is_ramped() {
    ActuatorController controller(1.0f, 100);
    controller.update(0.0f, 0, true, true, false, false);
    const ActuatorCommand cmd =
        controller.update(1.0f, 100, true, true, false, false);
    TEST_ASSERT_EQUAL_UINT8(26, cmd.rpwm); // 0.1 * 255, rounded.
}

void test_non_finite_and_out_of_range_commands_are_rejected() {
    ActuatorController controller;
    ActuatorCommand cmd =
        controller.update(NAN, 100, true, true, false, false);
    TEST_ASSERT_FALSE(cmd.valid);
    cmd = controller.update(1.2f, 200, true, true, false, false);
    TEST_ASSERT_FALSE(cmd.valid);
}


void test_global_safety_blocks_actuator_without_misreporting_signal_loss() {
    ActuatorController controller(10.0f, 100);
    const ActuatorCommand cmd =
        controller.update(-0.8f, 100, true, true, false, false, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.rpwm);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.lpwm);
    TEST_ASSERT_EQUAL_INT(0, cmd.direction);
    TEST_ASSERT_EQUAL(static_cast<int>(ActuatorState::BLOCKED_GLOBAL_SAFETY),
                      static_cast<int>(cmd.state));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_neutral_keeps_both_pwm_outputs_zero);
    RUN_TEST(test_positive_ch4_requests_extension_only);
    RUN_TEST(test_negative_ch4_requests_retraction_only);
    RUN_TEST(test_both_bridge_inputs_are_never_active_together);
    RUN_TEST(test_invalid_radio_signal_stops_immediately);
    RUN_TEST(test_missing_limit_configuration_blocks_motion);
    RUN_TEST(test_extension_limit_blocks_motion_into_limit);
    RUN_TEST(test_retraction_away_from_extension_limit_is_allowed);
    RUN_TEST(test_both_limits_active_raise_fault_and_stop);
    RUN_TEST(test_direction_change_has_zero_output_deadtime);
    RUN_TEST(test_speed_command_is_ramped);
    RUN_TEST(test_non_finite_and_out_of_range_commands_are_rejected);
    RUN_TEST(test_global_safety_blocks_actuator_without_misreporting_signal_loss);
    return UNITY_END();
}
