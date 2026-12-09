#include <unity.h>

#include <wheel_core/command.h>
#include <wheel_core/mixer.h>

using namespace wheel_core;

namespace {

constexpr ChannelTable<2> FRONT_BACK{{
    {26, 27, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2},
    {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
}};

const WheelSlot& slot(const CommandState& s, Wheel w) {
    return s.slots[static_cast<size_t>(w)];
}

}

void setUp() {}
void tearDown() {}

void test_set_clamps_and_stamps() {
    CommandState s;
    set(s, Wheel::RL, -999, Source::UDP, 4242);
    TEST_ASSERT_EQUAL_INT16(-255, slot(s, Wheel::RL).value);
    TEST_ASSERT_EQUAL_UINT32(4242, slot(s, Wheel::RL).received_ms);
    TEST_ASSERT_TRUE(slot(s, Wheel::RL).source == Source::UDP);
    TEST_ASSERT_TRUE(slot(s, Wheel::FL).source == Source::NONE);
}

void test_fresh_boundary() {
    WheelSlot w{100, 1000, Source::ROS};
    TEST_ASSERT_TRUE(fresh(w, 1000));
    TEST_ASSERT_TRUE(fresh(w, 1250));
    TEST_ASSERT_FALSE(fresh(w, 1251));
    TEST_ASSERT_FALSE(expired(w, 1250));
    TEST_ASSERT_TRUE(expired(w, 1251));
}

void test_never_set_is_neither_fresh_nor_expired() {
    WheelSlot w;
    TEST_ASSERT_FALSE(fresh(w, 0));
    TEST_ASSERT_FALSE(expired(w, 100000));
}

void test_fresh_across_millis_rollover() {
    WheelSlot w{50, 0xFFFFFFF0u, Source::ROS};
    TEST_ASSERT_TRUE(fresh(w, 0x00000010u));
    TEST_ASSERT_FALSE(fresh(w, 0x00000100u));
}

void test_command_newer_than_reader_clock_is_fresh() {
    CommandState s;
    set(s, Wheel::FL, 100, Source::ROS, 5003);
    TEST_ASSERT_TRUE(fresh(slot(s, Wheel::FL), 5000));
    TEST_ASSERT_FALSE(expired(slot(s, Wheel::FL), 5000));
}

void test_drop_only_touches_its_source() {
    CommandState s;
    set(s, Wheel::FL, 10, Source::ROS, 0);
    set(s, Wheel::FR, 20, Source::UDP, 0);
    drop(s, Source::ROS);
    TEST_ASSERT_TRUE(slot(s, Wheel::FL).source == Source::NONE);
    TEST_ASSERT_EQUAL_INT16(0, slot(s, Wheel::FL).value);
    TEST_ASSERT_TRUE(slot(s, Wheel::FR).source == Source::UDP);
    TEST_ASSERT_EQUAL_INT16(20, slot(s, Wheel::FR).value);
}

void test_last_value_wins_across_transports() {
    CommandState s;
    set(s, Wheel::FL, 100, Source::ROS, 10);
    set(s, Wheel::FL, -50, Source::UDP, 20);
    TEST_ASSERT_EQUAL_INT16(-50, slot(s, Wheel::FL).value);
    TEST_ASSERT_TRUE(slot(s, Wheel::FL).source == Source::UDP);
}

void test_partial_staleness_halves_then_stops() {
    CommandState s;
    set(s, Wheel::FL, -200, Source::ROS, 0);
    set(s, Wheel::FR, 200, Source::ROS, 200);
    int16_t out[2];
    mix(FRONT_BACK, s.slots, 300, out);
    TEST_ASSERT_EQUAL_INT16(100, out[0]);
    mix(FRONT_BACK, s.slots, 451, out);
    TEST_ASSERT_EQUAL_INT16(0, out[0]);
}

void test_stale_trip_counts_expiry_not_commanded_zero() {
    CommandState s;
    set(s, Wheel::FL, -200, Source::ROS, 0);
    set(s, Wheel::FR, 200, Source::ROS, 0);
    const int16_t prev[2] = {200, 0};
    int16_t out[2];

    mix(FRONT_BACK, s.slots, 251, out);
    StaleReport r = stale_trips(FRONT_BACK.channels, 2, prev, out, s.slots, 251);
    TEST_ASSERT_EQUAL_UINT8(1, r.channels_tripped);
    TEST_ASSERT_EQUAL_UINT8(0b0011, r.wheel_mask);
    TEST_ASSERT_EQUAL_UINT32(251, r.oldest_age_ms);

    set(s, Wheel::FL, 0, Source::ROS, 300);
    set(s, Wheel::FR, 0, Source::ROS, 300);
    mix(FRONT_BACK, s.slots, 300, out);
    r = stale_trips(FRONT_BACK.channels, 2, prev, out, s.slots, 300);
    TEST_ASSERT_EQUAL_UINT8(0, r.channels_tripped);
}

void test_dropped_transport_is_not_a_watchdog_trip() {
    CommandState s;
    set(s, Wheel::FL, -200, Source::ROS, 0);
    set(s, Wheel::FR, 200, Source::ROS, 0);
    drop(s, Source::ROS);
    const int16_t prev[2] = {200, 0};
    int16_t out[2];
    mix(FRONT_BACK, s.slots, 10, out);
    StaleReport r = stale_trips(FRONT_BACK.channels, 2, prev, out, s.slots, 10);
    TEST_ASSERT_EQUAL_INT16(0, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0, r.channels_tripped);
}

void test_any_fresh() {
    CommandState s;
    TEST_ASSERT_FALSE(any_fresh(s.slots, 0));
    set(s, Wheel::RR, 1, Source::UDP, 0);
    TEST_ASSERT_TRUE(any_fresh(s.slots, 250));
    TEST_ASSERT_FALSE(any_fresh(s.slots, 251));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_set_clamps_and_stamps);
    RUN_TEST(test_fresh_boundary);
    RUN_TEST(test_never_set_is_neither_fresh_nor_expired);
    RUN_TEST(test_fresh_across_millis_rollover);
    RUN_TEST(test_command_newer_than_reader_clock_is_fresh);
    RUN_TEST(test_drop_only_touches_its_source);
    RUN_TEST(test_last_value_wins_across_transports);
    RUN_TEST(test_partial_staleness_halves_then_stops);
    RUN_TEST(test_stale_trip_counts_expiry_not_commanded_zero);
    RUN_TEST(test_dropped_transport_is_not_a_watchdog_trip);
    RUN_TEST(test_any_fresh);
    return UNITY_END();
}
