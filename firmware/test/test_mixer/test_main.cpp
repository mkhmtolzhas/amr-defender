#include <unity.h>

#include <wheel_core/mixer.h>

using namespace wheel_core;

namespace {

constexpr uint32_t NOW = 1000;

constexpr ChannelTable<2> FRONT_BACK{{
    {26, 27, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2},
    {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
}};

constexpr ChannelTable<2> SIDES{{
    {26, 27, {{Wheel::FR, +1}, {Wheel::RR, +1}}, 2},
    {33, 25, {{Wheel::FL, +1}, {Wheel::RL, +1}}, 2},
}};

constexpr ChannelTable<4> PER_WHEEL{{
    {26, 27, {{Wheel::FL, +1}, {Wheel::FL, +1}}, 1},
    {33, 25, {{Wheel::FR, +1}, {Wheel::FR, +1}}, 1},
    {16, 17, {{Wheel::RL, +1}, {Wheel::RL, +1}}, 1},
    {18, 19, {{Wheel::RR, +1}, {Wheel::RR, +1}}, 1},
}};

void fill(WheelSlot (&slots)[WHEEL_COUNT], int16_t fl, int16_t fr, int16_t rl, int16_t rr) {
    const int16_t values[WHEEL_COUNT] = {fl, fr, rl, rr};
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        slots[i] = WheelSlot{values[i], NOW, Source::ROS};
    }
}

template <size_t N>
void expect_mix(const ChannelTable<N>& table, int16_t fl, int16_t fr, int16_t rl, int16_t rr,
                const int16_t (&expected)[N]) {
    WheelSlot slots[WHEEL_COUNT];
    fill(slots, fl, fr, rl, rr);
    int16_t out[N];
    mix(table, slots, NOW, out);
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, out, N);
}

}

void setUp() {}
void tearDown() {}

void test_clamp_limits_range() {
    TEST_ASSERT_EQUAL_INT16(-255, clamp_pwm(-300));
    TEST_ASSERT_EQUAL_INT16(255, clamp_pwm(999));
    TEST_ASSERT_EQUAL_INT16(0, clamp_pwm(0));
    TEST_ASSERT_EQUAL_INT16(-255, clamp_pwm(INT32_MIN));
    TEST_ASSERT_EQUAL_INT16(255, clamp_pwm(INT32_MAX));
    TEST_ASSERT_EQUAL_INT16(-17, clamp_pwm(-17));
}

void test_strafe_left_drives_both_pairs_forward() {
    expect_mix(FRONT_BACK, -200, 200, 200, -200, {200, 200});
}

void test_rotation_drives_pairs_apart() {
    expect_mix(FRONT_BACK, -200, 200, -200, 200, {200, -200});
}

void test_forward_cancels_on_front_back_wiring() {
    expect_mix(FRONT_BACK, 180, 180, 180, 180, {0, 0});
}

void test_forward_drives_both_sides_forward() {
    expect_mix(SIDES, 180, 180, 180, 180, {180, 180});
}

void test_rotation_drives_sides_apart() {
    expect_mix(SIDES, -200, 200, -200, 200, {200, -200});
}

void test_strafe_cancels_on_side_wiring() {
    expect_mix(SIDES, -200, 200, 200, -200, {0, 0});
}

void test_single_wheel_halves_and_truncates_toward_zero() {
    expect_mix(FRONT_BACK, 255, 0, 0, 0, {-127, 0});
    expect_mix(FRONT_BACK, 0, 0, 0, 255, {0, -127});
}

void test_per_wheel_table_passes_values_through() {
    expect_mix(PER_WHEEL, 10, -20, 255, -255, {10, -20, 255, -255});
}

void test_bridge_levels() {
    BridgeLevels fwd = channel_output(120);
    TEST_ASSERT_EQUAL_UINT8(120, fwd.a);
    TEST_ASSERT_EQUAL_UINT8(0, fwd.b);
    BridgeLevels rev = channel_output(-90);
    TEST_ASSERT_EQUAL_UINT8(0, rev.a);
    TEST_ASSERT_EQUAL_UINT8(90, rev.b);
    BridgeLevels brake = channel_output(0);
    TEST_ASSERT_EQUAL_UINT8(255, brake.a);
    TEST_ASSERT_EQUAL_UINT8(255, brake.b);
}

constexpr ChannelTable<2> L298N_PAIRS{{
    {13, 14, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2, 25},
    {27, 26, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2, 33},
}};

void test_enabled_levels() {
    EnabledLevels fwd = enabled_output(120);
    TEST_ASSERT_TRUE(fwd.a);
    TEST_ASSERT_FALSE(fwd.b);
    TEST_ASSERT_EQUAL_UINT8(120, fwd.en);
    EnabledLevels rev = enabled_output(-90);
    TEST_ASSERT_FALSE(rev.a);
    TEST_ASSERT_TRUE(rev.b);
    TEST_ASSERT_EQUAL_UINT8(90, rev.en);
    EnabledLevels brake = enabled_output(0);
    TEST_ASSERT_TRUE(brake.a);
    TEST_ASSERT_TRUE(brake.b);
    TEST_ASSERT_EQUAL_UINT8(255, brake.en);
}

void test_l298n_table_strafes_and_turns() {
    TEST_ASSERT_TRUE(table_valid(L298N_PAIRS, 2));
    expect_mix(L298N_PAIRS, -200, 200, 200, -200, {200, 200});
    expect_mix(L298N_PAIRS, -200, 200, -200, 200, {200, -200});
    expect_mix(L298N_PAIRS, 180, 180, 180, 180, {0, 0});
}

void test_enable_pin_validation() {
    TEST_ASSERT_FALSE(table_valid(L298N_PAIRS, 25));  // LED on an EN pin
    constexpr ChannelTable<2> en_on_in{{
        {13, 14, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2, 26},
        {27, 26, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2, 33},
    }};
    TEST_ASSERT_FALSE(pins_unique(en_on_in, 2));
    constexpr ChannelTable<2> mixed{{
        {13, 14, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2, 25},
        {27, 26, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
    }};
    TEST_ASSERT_FALSE(enable_pins_consistent(mixed));
    TEST_ASSERT_FALSE(table_valid(mixed, 2));
}

void test_table_validation() {
    TEST_ASSERT_TRUE(table_valid(FRONT_BACK, 2));
    TEST_ASSERT_TRUE(table_valid(SIDES, 2));
    TEST_ASSERT_TRUE(table_valid(PER_WHEEL, 2));
    TEST_ASSERT_FALSE(table_valid(FRONT_BACK, 26));

    constexpr ChannelTable<2> duplicated_wheel{{
        {26, 27, {{Wheel::FL, -1}, {Wheel::FL, +1}}, 2},
        {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
    }};
    TEST_ASSERT_FALSE(each_wheel_once(duplicated_wheel));

    constexpr ChannelTable<2> bad_sign{{
        {26, 27, {{Wheel::FL, 0}, {Wheel::FR, +1}}, 2},
        {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
    }};
    TEST_ASSERT_FALSE(signs_valid(bad_sign));

    constexpr ChannelTable<2> bad_count{{
        {26, 27, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 3},
        {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
    }};
    TEST_ASSERT_FALSE(term_counts_valid(bad_count));

    constexpr ChannelTable<2> shared_pin{{
        {26, 27, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2},
        {27, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
    }};
    TEST_ASSERT_FALSE(pins_unique(shared_pin, 2));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_clamp_limits_range);
    RUN_TEST(test_strafe_left_drives_both_pairs_forward);
    RUN_TEST(test_rotation_drives_pairs_apart);
    RUN_TEST(test_forward_cancels_on_front_back_wiring);
    RUN_TEST(test_forward_drives_both_sides_forward);
    RUN_TEST(test_rotation_drives_sides_apart);
    RUN_TEST(test_strafe_cancels_on_side_wiring);
    RUN_TEST(test_single_wheel_halves_and_truncates_toward_zero);
    RUN_TEST(test_per_wheel_table_passes_values_through);
    RUN_TEST(test_bridge_levels);
    RUN_TEST(test_table_validation);
    RUN_TEST(test_enabled_levels);
    RUN_TEST(test_l298n_table_strafes_and_turns);
    RUN_TEST(test_enable_pin_validation);
    return UNITY_END();
}
