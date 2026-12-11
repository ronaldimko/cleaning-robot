#include <unity.h>
#include "relay_logic.h"
#include "../../src/relay_logic.cpp"

#include <math.h>

void test_reverse_switch_waits_for_zero_then_deadtime() {
    TrackRelayLogic logic;
    TEST_ASSERT_FALSE(logic.update(-0.7f, 0.5f, 100, 300, 0.01f));
    TEST_ASSERT_FALSE(logic.isReverse());
    TEST_ASSERT_FALSE(logic.update(-0.7f, 0.005f, 110, 300, 0.01f));
    TEST_ASSERT_TRUE(logic.isSwitching());
    TEST_ASSERT_FALSE(logic.update(-0.7f, -0.1f, 200, 300, 0.01f));
    TEST_ASSERT_FALSE(logic.isReverse());
    TEST_ASSERT_TRUE(logic.update(-0.7f, -0.7f, 410, 300, 0.01f));
    TEST_ASSERT_TRUE(logic.isReverse());
    TEST_ASSERT_FALSE(logic.isSwitching());
}

void test_neutral_keeps_last_direction() {
    TrackRelayLogic logic;
    TEST_ASSERT_TRUE(logic.update(0.5f, 0.5f, 0, 300, 0.01f));
    TEST_ASSERT_TRUE(logic.update(0.0f, 0.0f, 10, 300, 0.01f));
    TEST_ASSERT_FALSE(logic.isReverse());
}

void test_cancel_pending_reverse_when_target_returns_to_current_direction() {
    TrackRelayLogic logic;
    logic.update(0.5f, 0.5f, 0, 300, 0.01f);
    logic.update(-0.5f, 0.005f, 100, 300, 0.01f);
    TEST_ASSERT_TRUE(logic.isSwitching());
    TEST_ASSERT_TRUE(logic.update(0.5f, 0.0f, 150, 300, 0.01f));
    TEST_ASSERT_FALSE(logic.isReverse());
    TEST_ASSERT_FALSE(logic.isSwitching());
}

void test_bad_values_block_output() {
    TrackRelayLogic logic;
    TEST_ASSERT_FALSE(logic.update(NAN, 0.0f, 0, 300, 0.01f));
    TEST_ASSERT_FALSE(logic.update(-0.5f, 1.5f, 10, 300, 0.01f));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_reverse_switch_waits_for_zero_then_deadtime);
    RUN_TEST(test_neutral_keeps_last_direction);
    RUN_TEST(test_cancel_pending_reverse_when_target_returns_to_current_direction);
    RUN_TEST(test_bad_values_block_output);
    return UNITY_END();
}
