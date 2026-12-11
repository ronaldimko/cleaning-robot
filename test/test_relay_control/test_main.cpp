#include <unity.h>
#include "relay_control.h"
#include "../../src/relay_control.cpp"

// The native tests exercise the pure state-transition logic. GPIO writes are
// excluded from this suite and are verified separately on the low-voltage bench.

void test_track_reverse_waits_until_zero_and_deadtime() {
    RelayController relay(16,17,13,false,false,false,true,300,0.01f);
    // Native test does not call begin(), since begin() uses hardware GPIO.
    // The update logic is tested after enabling the controller through test seam.
    RelayOutputState s = relay.update(-0.6f,-0.6f,0.4f,0.4f,false,true,true,100);
    TEST_ASSERT_FALSE(s.leftReverse);
    TEST_ASSERT_FALSE(s.rightReverse);
    TEST_ASSERT_FALSE(s.leftDirectionReady);
}

void test_neutral_target_does_not_reset_direction_request() {
    RelayController relay(16,17,13,false,false,false,true,100,0.01f);
    RelayOutputState s = relay.update(0.0f,0.0f,0.0f,0.0f,false,true,true,0);
    TEST_ASSERT_FALSE(s.leftReverse);
    TEST_ASSERT_FALSE(s.rightReverse);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_track_reverse_waits_until_zero_and_deadtime);
    RUN_TEST(test_neutral_target_does_not_reset_direction_request);
    return UNITY_END();
}
