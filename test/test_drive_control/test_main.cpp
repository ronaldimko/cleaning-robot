#include <unity.h>
#include "drive_control.h"
#include "../../src/drive_control.cpp"

#include <math.h>

void test_neutral_produces_zero() {
    const DriveCommand cmd = DriveMixer::mix(0.0f, 0.0f);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.right);
}

void test_straight_forward_and_reverse() {
    DriveCommand cmd = DriveMixer::mix(1.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, cmd.right);

    cmd = DriveMixer::mix(-1.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, -1.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, -1.0f, cmd.right);
}

void test_turning_while_moving() {
    const DriveCommand cmd = DriveMixer::mix(0.5f, 0.25f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.75f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.25f, cmd.right);
}

void test_pivot_turn() {
    const DriveCommand cmd = DriveMixer::mix(0.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, -1.0f, cmd.right);
}

void test_mixing_is_normalized_without_clipping_ratio() {
    const DriveCommand cmd = DriveMixer::mix(1.0f, 1.0f);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.right);

    const DriveCommand diagonal = DriveMixer::mix(1.0f, 0.5f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, diagonal.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f / 3.0f, diagonal.right);
}

void test_out_of_range_and_nan_inputs_are_rejected() {
    const DriveCommand high = DriveMixer::mix(1.1f, 0.0f);
    TEST_ASSERT_FALSE(high.valid);

    const DriveCommand nanCmd = DriveMixer::mix(NAN, 0.0f);
    TEST_ASSERT_FALSE(nanCmd.valid);
}

void test_slew_limiter_ramps_and_invalid_input_stops_immediately() {
    DriveController controller(1.0f);

    DriveCommand cmd = controller.update(1.0f, 0.0f, 1000, true);
    TEST_ASSERT_TRUE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.left);

    cmd = controller.update(1.0f, 0.0f, 1100, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, cmd.right);

    cmd = controller.update(0.0f, 0.0f, 1200, true);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.right);

    controller.update(1.0f, 0.0f, 1300, true);
    cmd = controller.update(0.0f, 0.0f, 1400, false);
    TEST_ASSERT_FALSE(cmd.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.left);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cmd.right);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_neutral_produces_zero);
    RUN_TEST(test_straight_forward_and_reverse);
    RUN_TEST(test_turning_while_moving);
    RUN_TEST(test_pivot_turn);
    RUN_TEST(test_mixing_is_normalized_without_clipping_ratio);
    RUN_TEST(test_out_of_range_and_nan_inputs_are_rejected);
    RUN_TEST(test_slew_limiter_ramps_and_invalid_input_stops_immediately);
    return UNITY_END();
}
