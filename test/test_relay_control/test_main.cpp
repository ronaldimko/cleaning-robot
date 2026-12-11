#include <unity.h>
#include "relay_mapping.h"
#include "../../src/relay_mapping.cpp"

#include <math.h>

void test_three_relay_outputs_follow_channels_one_to_three() {
    RelayRequests r = mapRelayRequests(-0.6f, 0.0f, false,
                                       true, true, 0.01f);
    TEST_ASSERT_TRUE(r.permitted);
    TEST_ASSERT_TRUE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);

    r = mapRelayRequests(0.0f, -0.7f, false,
                         true, true, 0.01f);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_TRUE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);

    r = mapRelayRequests(0.0f, 0.0f, true,
                         true, true, 0.01f);
    TEST_ASSERT_TRUE(r.ch3Reverse);
}

void test_all_three_relays_are_blocked_on_invalid_input_or_missing_permit() {
    RelayRequests r = mapRelayRequests(-1.0f, -1.0f, true,
                                       false, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);

    r = mapRelayRequests(-1.0f, -1.0f, true,
                         true, false, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);
}

void test_neutral_and_invalid_values_do_not_activate_relay_requests() {
    RelayRequests r = mapRelayRequests(0.005f, -0.005f, false,
                                       true, true, 0.01f);
    TEST_ASSERT_TRUE(r.permitted);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);

    r = mapRelayRequests(NAN, 0.0f, false,
                         true, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);

    r = mapRelayRequests(1.1f, 0.0f, false,
                         true, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);

    r = mapRelayRequests(0.0f, 0.0f, false,
                         true, true, NAN);
    TEST_ASSERT_FALSE(r.permitted);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_three_relay_outputs_follow_channels_one_to_three);
    RUN_TEST(test_all_three_relays_are_blocked_on_invalid_input_or_missing_permit);
    RUN_TEST(test_neutral_and_invalid_values_do_not_activate_relay_requests);
    return UNITY_END();
}
