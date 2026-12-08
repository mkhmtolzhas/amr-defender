#include <unity.h>

#include <wheel_core/led.h>

using namespace wheel_core;

void setUp() {}
void tearDown() {}

void test_link_state_selection() {
    TEST_ASSERT_TRUE(link_state(false, false) == LinkState::NO_WIFI);
    TEST_ASSERT_TRUE(link_state(false, true) == LinkState::NO_WIFI);
    TEST_ASSERT_TRUE(link_state(true, false) == LinkState::WAITING);
    TEST_ASSERT_TRUE(link_state(true, true) == LinkState::ACTIVE);
}

void test_no_wifi_blinks_at_5hz() {
    TEST_ASSERT_TRUE(led_on(LinkState::NO_WIFI, 0));
    TEST_ASSERT_TRUE(led_on(LinkState::NO_WIFI, 99));
    TEST_ASSERT_FALSE(led_on(LinkState::NO_WIFI, 100));
    TEST_ASSERT_FALSE(led_on(LinkState::NO_WIFI, 199));
    TEST_ASSERT_TRUE(led_on(LinkState::NO_WIFI, 200));
}

void test_waiting_blinks_at_1hz() {
    TEST_ASSERT_TRUE(led_on(LinkState::WAITING, 0));
    TEST_ASSERT_TRUE(led_on(LinkState::WAITING, 499));
    TEST_ASSERT_FALSE(led_on(LinkState::WAITING, 500));
    TEST_ASSERT_FALSE(led_on(LinkState::WAITING, 999));
    TEST_ASSERT_TRUE(led_on(LinkState::WAITING, 1000));
}

void test_active_is_steady() {
    for (uint32_t t = 0; t < 2000; t += 37) {
        TEST_ASSERT_TRUE(led_on(LinkState::ACTIVE, t));
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_link_state_selection);
    RUN_TEST(test_no_wifi_blinks_at_5hz);
    RUN_TEST(test_waiting_blinks_at_1hz);
    RUN_TEST(test_active_is_steady);
    return UNITY_END();
}
