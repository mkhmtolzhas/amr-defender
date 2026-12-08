#include <unity.h>

#include <cstring>

#include <wheel_core/udp_packet.h>

using namespace wheel_core;

namespace {

bool parse_str(const char* s, UdpPacket& p) {
    return parse(s, std::strlen(s), p);
}

bool rejects(const char* s) {
    UdpPacket p;
    return !parse_str(s, p);
}

}

void setUp() {}
void tearDown() {}

void test_parses_contract_example() {
    UdpPacket p;
    TEST_ASSERT_TRUE(parse_str("D 1042 180 -180 -180 180\n", p));
    TEST_ASSERT_EQUAL_UINT32(1042, p.seq);
    const int32_t expected[4] = {180, -180, -180, 180};
    TEST_ASSERT_EQUAL_INT32_ARRAY(expected, p.values, 4);
}

void test_newline_is_optional() {
    UdpPacket p;
    TEST_ASSERT_TRUE(parse_str("D 7 1 2 3 4", p));
    TEST_ASSERT_EQUAL_INT32(4, p.values[3]);
}

void test_extremes() {
    UdpPacket p;
    TEST_ASSERT_TRUE(parse_str("D 4294967295 -255 0 0 255", p));
    TEST_ASSERT_EQUAL_UINT32(4294967295u, p.seq);
    TEST_ASSERT_TRUE(parse_str("D 0 -2147483648 2147483647 0 0", p));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, p.values[0]);
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, p.values[1]);
}

void test_rejects_malformed() {
    TEST_ASSERT_TRUE(rejects(""));
    TEST_ASSERT_TRUE(rejects("X 1 2 3 4 5"));
    TEST_ASSERT_TRUE(rejects("D 1 2 3 4"));
    TEST_ASSERT_TRUE(rejects("D 1 2 3 4 5 6"));
    TEST_ASSERT_TRUE(rejects("D 1  2 3 4 5"));
    TEST_ASSERT_TRUE(rejects("D 4294967296 0 0 0 0"));
    TEST_ASSERT_TRUE(rejects("D 1 2147483648 0 0 0"));
    TEST_ASSERT_TRUE(rejects("D 1 -2147483649 0 0 0"));
    TEST_ASSERT_TRUE(rejects("D -1 0 0 0 0"));
    TEST_ASSERT_TRUE(rejects("D 1 +5 0 0 0"));
    TEST_ASSERT_TRUE(rejects("D 1 - 0 0 0"));
    TEST_ASSERT_TRUE(rejects("abc"));
    TEST_ASSERT_TRUE(rejects("D 1 2 3 4 5\nx"));
    TEST_ASSERT_TRUE(rejects("D 1 2 3 4 5\n\n"));
    TEST_ASSERT_TRUE(rejects("D 1 2 3 4 5 "));
    TEST_ASSERT_TRUE(rejects("D1 2 3 4 5"));
}

void test_rejects_oversize() {
    char buf[80];
    std::memset(buf, ' ', sizeof(buf));
    std::memcpy(buf, "D 1 0 0 0 0", 11);
    UdpPacket p;
    TEST_ASSERT_TRUE(parse(buf, 11, p));
    TEST_ASSERT_FALSE(parse(buf, UDP_MAX_LEN + 1, p));
}

void test_seq_must_grow() {
    UdpState st;
    TEST_ASSERT_TRUE(accept(st, 1042, 0));
    TEST_ASSERT_FALSE(accept(st, 1042, 10));
    TEST_ASSERT_FALSE(accept(st, 1041, 20));
    TEST_ASSERT_TRUE(accept(st, 1043, 30));
    TEST_ASSERT_EQUAL_UINT32(1043, st.last_seq);
    TEST_ASSERT_EQUAL_UINT32(30, st.last_ms);
}

void test_seq_wraps() {
    UdpState st;
    TEST_ASSERT_TRUE(accept(st, 4294967295u, 0));
    TEST_ASSERT_TRUE(accept(st, 0, 33));
    TEST_ASSERT_TRUE(accept(st, 1, 66));
}

void test_first_packet_takes_any_seq() {
    UdpState st;
    TEST_ASSERT_FALSE(st.has_last);
    TEST_ASSERT_TRUE(accept(st, 3000000000u, 5));
    TEST_ASSERT_TRUE(st.has_last);
}

void test_silence_resets_seq() {
    UdpState st;
    TEST_ASSERT_TRUE(accept(st, 500000, 1000));
    TEST_ASSERT_FALSE(accept(st, 1, 1250));
    TEST_ASSERT_TRUE(accept(st, 1, 1251));
    TEST_ASSERT_EQUAL_UINT32(1, st.last_seq);
}

void test_rejected_packet_does_not_refresh_silence_clock() {
    UdpState st;
    TEST_ASSERT_TRUE(accept(st, 10, 0));
    TEST_ASSERT_FALSE(accept(st, 5, 200));
    TEST_ASSERT_TRUE(accept(st, 1, 251));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_parses_contract_example);
    RUN_TEST(test_newline_is_optional);
    RUN_TEST(test_extremes);
    RUN_TEST(test_rejects_malformed);
    RUN_TEST(test_rejects_oversize);
    RUN_TEST(test_seq_must_grow);
    RUN_TEST(test_seq_wraps);
    RUN_TEST(test_first_packet_takes_any_seq);
    RUN_TEST(test_silence_resets_seq);
    RUN_TEST(test_rejected_packet_does_not_refresh_silence_clock);
    return UNITY_END();
}
