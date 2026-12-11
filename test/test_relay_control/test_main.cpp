#include <unity.h>
#include "relay_mapping.h"
#include "../../src/relay_mapping.cpp"

#include <math.h>

void test_one_relay_is_assigned_to_each_channel() {
    RelayRequests r = mapRelayRequests(-0.6f, 0.0f, false, false,
                                       true, true, false, 0.01f);
    TEST_ASSERT_TRUE(r.permitted);
    TEST_ASSERT_TRUE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);
    TEST_ASSERT_FALSE(r.ch4Reverse);

    r = mapRelayRequests(0.0f, -0.7f, false, false,
                         true, true, false, 0.01f);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_TRUE(r.ch2Reverse);
}

void test_ch3_and_ch4_use_dedicated_direction_requests() {
    RelayRequests r = mapRelayRequests(0.0f, 0.0f, true, true,
                                       true, true, false, 0.01f);
    TEST_ASSERT_TRUE(r.ch3Reverse);
    TEST_ASSERT_FALSE(r.ch4Reverse);
    TEST_ASSERT_FALSE(r.ch4Allowed);

    r = mapRelayRequests(0.0f, 0.0f, true, true,
                         true, true, true, 0.01f);
    TEST_ASSERT_TRUE(r.ch4Allowed);
    TEST_ASSERT_TRUE(r.ch4Reverse);
}

void test_ch4_is_always_gated_when_actuator_is_not_configured() {
    RelayRequests r = mapRelayRequests(0.0f, 0.0f, false, true,
                                       true, true, false, 0.01f);
    TEST_ASSERT_FALSE(r.ch4Allowed);
    TEST_ASSERT_FALSE(r.ch4Reverse);
}

void test_all_relays_are_blocked_on_invalid_input_or_missing_permit() {
    RelayRequests r = mapRelayRequests(-1.0f, -1.0f, true, true,
                                       false, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
    TEST_ASSERT_FALSE(r.ch3Reverse);
    TEST_ASSERT_FALSE(r.ch4Reverse);

    r = mapRelayRequests(-1.0f, -1.0f, true, true,
                         true, false, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);
    TEST_ASSERT_FALSE(r.ch1Reverse);
}

void test_neutral_and_invalid_values_do_not_activate_relay_requests() {
    RelayRequests r = mapRelayRequests(0.005f, -0.005f, false, false,
                                       true, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);

    r = mapRelayRequests(NAN, 0.0f, false, false,
                         true, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);

    r = mapRelayRequests(1.1f, 0.0f, false, false,
                         true, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.permitted);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_one_relay_is_assigned_to_each_channel);
    RUN_TEST(test_ch3_and_ch4_use_dedicated_direction_requests);
    RUN_TEST(test_ch4_is_always_gated_when_actuator_is_not_configured);
    RUN_TEST(test_all_relays_are_blocked_on_invalid_input_or_missing_permit);
    RUN_TEST(test_neutral_and_invalid_values_do_not_activate_relay_requests);
    return UNITY_END();
}
