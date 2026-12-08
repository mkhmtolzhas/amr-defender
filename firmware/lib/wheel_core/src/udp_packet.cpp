#include <wheel_core/udp_packet.h>

namespace wheel_core {

namespace {

bool is_digit(char c) {
    return c >= '0' && c <= '9';
}

bool read_magnitude(const char* buf, size_t len, size_t& i, uint64_t limit, uint64_t& value) {
    if (i >= len || !is_digit(buf[i])) {
        return false;
    }
    value = 0;
    while (i < len && is_digit(buf[i])) {
        value = value * 10 + static_cast<uint64_t>(buf[i] - '0');
        if (value > limit) {
            return false;
        }
        ++i;
    }
    return true;
}

bool read_space(const char* buf, size_t len, size_t& i) {
    if (i >= len || buf[i] != ' ') {
        return false;
    }
    ++i;
    return true;
}

bool read_u32(const char* buf, size_t len, size_t& i, uint32_t& out) {
    uint64_t v = 0;
    if (!read_magnitude(buf, len, i, UINT32_MAX, v)) {
        return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

bool read_i32(const char* buf, size_t len, size_t& i, int32_t& out) {
    const bool negative = i < len && buf[i] == '-';
    if (negative) {
        ++i;
    }
    const uint64_t limit = negative ? static_cast<uint64_t>(INT32_MAX) + 1 : INT32_MAX;
    uint64_t v = 0;
    if (!read_magnitude(buf, len, i, limit, v)) {
        return false;
    }
    out = negative ? static_cast<int32_t>(-static_cast<int64_t>(v)) : static_cast<int32_t>(v);
    return true;
}

}

bool parse(const char* buf, size_t len, UdpPacket& out) {
    if (len == 0 || len > UDP_MAX_LEN) {
        return false;
    }
    if (buf[len - 1] == '\n') {
        --len;
    }
    if (len == 0 || buf[0] != 'D') {
        return false;
    }
    size_t i = 1;
    UdpPacket packet;
    if (!read_space(buf, len, i) || !read_u32(buf, len, i, packet.seq)) {
        return false;
    }
    for (int32_t& value : packet.values) {
        if (!read_space(buf, len, i) || !read_i32(buf, len, i, value)) {
            return false;
        }
    }
    if (i != len) {
        return false;
    }
    out = packet;
    return true;
}

bool accept(UdpState& state, uint32_t seq, uint32_t now) {
    const bool stream_alive = state.has_last && now - state.last_ms <= FRESH_MS;
    if (stream_alive && static_cast<int32_t>(seq - state.last_seq) <= 0) {
        return false;
    }
    state.has_last = true;
    state.last_seq = seq;
    state.last_ms = now;
    return true;
}

}
