#include "udp_link.h"

#include <Arduino.h>
#include <WiFiUdp.h>

#include <wheel_core/command.h>
#include <wheel_core/udp_packet.h>

#include "shared_state.h"

using namespace wheel_core;

namespace {

WiFiUDP g_udp;
bool g_open = false;
UdpState g_state;
bool g_first_pending = false;
UdpFirstPacket g_first;

void count(uint32_t CommandState::*counter) {
    shared::with_state([&](CommandState& state, MotorReport&) { ++(state.*counter); });
}

void apply(const UdpPacket& packet, uint32_t now) {
    shared::with_state([&](CommandState& state, MotorReport&) {
        for (size_t i = 0; i < WHEEL_COUNT; ++i) {
            set(state, static_cast<Wheel>(i), packet.values[i], Source::UDP, now);
        }
        ++state.udp_rx;
    });
    shared::notify_motors();
}

}

void udp_link_begin(uint16_t port) {
    if (g_open) {
        g_udp.stop();
    }
    g_open = g_udp.begin(port) == 1;
}

void udp_link_step() {
    if (!g_open) {
        return;
    }
    char buf[UDP_MAX_LEN + 1];
    while (const int size = g_udp.parsePacket()) {
#ifdef LATENCY_PROBE_PIN
        digitalWrite(LATENCY_PROBE_PIN, HIGH);
#endif
        if (size <= 0 || static_cast<size_t>(size) > UDP_MAX_LEN) {
            count(&CommandState::udp_dropped_bad);
            continue;
        }
        const int len = g_udp.read(buf, sizeof(buf));
        UdpPacket packet;
        if (len <= 0 || !parse(buf, static_cast<size_t>(len), packet)) {
            count(&CommandState::udp_dropped_bad);
            continue;
        }
        const uint32_t now = millis();
        const bool after_silence = !g_state.has_last || now - g_state.last_ms > FRESH_MS;
        if (!accept(g_state, packet.seq, now)) {
            count(&CommandState::udp_dropped_seq);
            continue;
        }
        apply(packet, now);
        if (after_silence) {
            g_first = {g_udp.remoteIP(), packet.seq};
            g_first_pending = true;
        }
    }
}

bool udp_link_take_first(UdpFirstPacket& out) {
    if (!g_first_pending) {
        return false;
    }
    out = g_first;
    g_first_pending = false;
    return true;
}
