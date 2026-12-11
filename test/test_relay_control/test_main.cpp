#include <unity.h>
#include "relay_mapping.h"
#include "drive_control.h"
#include "../../src/relay_mapping.cpp"
#include "../../src/drive_control.cpp"

#include <math.h>

void test_relay_directions_follow_mixed_left_and_right_track_commands() {
    // Поворот на месте вправо: левая гусеница вперёд, правая назад.
    DriveCommand turnRight = DriveMixer::mix(0.0f, 1.0f);
    TEST_ASSERT_TRUE(turnRight.valid);
    RelayRequests r = mapRelayRequests(turnRight.left, turnRight.right,
                                       false, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_TRUE(r.ch2Reverse);

    // Поворот на месте влево: левая назад, правая вперёд.
    DriveCommand turnLeft = DriveMixer::mix(0.0f, -1.0f);
    r = mapRelayRequests(turnLeft.left, turnLeft.right,
                         false, true, true, 0.01f);
    TEST_ASSERT_TRUE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);

    // Движение вперёд по дуге: обе гусеницы вперёд, реверс не нужен.
    DriveCommand forwardArc = DriveMixer::mix(0.7f, 0.2f);
    r = mapRelayRequests(forwardArc.left, forwardArc.right,
                         false, true, true, 0.01f);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);

    // Движение назад по дуге: обе гусеницы назад, включаются оба реле реверса.
    DriveCommand reverseArc = DriveMixer::mix(-0.7f, 0.2f);
    r = mapRelayRequests(reverseArc.left, reverseArc.right,
                         false, true, true, 0.01f);
    TEST_ASSERT_TRUE(r.ch1Reverse);
    TEST_ASSERT_TRUE(r.ch2Reverse);
}

void test_brush_reversal_is_independent() {
    RelayRequests r = mapRelayRequests(0.5f, 0.5f, true,
                                       true, true, 0.01f);
    TEST_ASSERT_TRUE(r.ch3Reverse);
    TEST_ASSERT_FALSE(r.ch1Reverse);
    TEST_ASSERT_FALSE(r.ch2Reverse);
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

void test_relay_permit_is_not_blocked_by_dac_in_bench_mode() {
    // В стендовом режиме можно проверить SSR, даже если один из DAC не отвечает.
    TEST_ASSERT_TRUE(relayControlPermit(true, false, true));

    // Но ARM/радиоблокировка обязательна всегда.
    TEST_ASSERT_FALSE(relayControlPermit(false, false, true));
    TEST_ASSERT_FALSE(relayControlPermit(false, true, true));
}

void test_normal_mode_requires_healthy_dacs_for_relay_direction() {
    TEST_ASSERT_FALSE(relayControlPermit(true, false, false));
    TEST_ASSERT_TRUE(relayControlPermit(true, true, false));
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_relay_directions_follow_mixed_left_and_right_track_commands);
    RUN_TEST(test_brush_reversal_is_independent);
    RUN_TEST(test_all_three_relays_are_blocked_on_invalid_input_or_missing_permit);
    RUN_TEST(test_neutral_and_invalid_values_do_not_activate_relay_requests);
    RUN_TEST(test_relay_permit_is_not_blocked_by_dac_in_bench_mode);
    RUN_TEST(test_normal_mode_requires_healthy_dacs_for_relay_direction);
    return UNITY_END();
}
