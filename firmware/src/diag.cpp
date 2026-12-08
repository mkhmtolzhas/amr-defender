#include "diag.h"

#include <Arduino.h>

#include <wheel_core/command.h>
#include <wheel_core/led.h>

#include "shared_state.h"
#include "udp_link.h"

using namespace wheel_core;

namespace {

constexpr const char* WHEEL_NAMES[WHEEL_COUNT] = {"fl", "fr", "rl", "rr"};
constexpr uint32_t STATUS_EVERY_MS = 1000;

bool g_agent_was_connected = false;
uint32_t g_last_status = 0;

unsigned long ul(uint32_t v) {
    return static_cast<unsigned long>(v);
}

const char* link_name(LinkState link) {
    switch (link) {
        case LinkState::NO_WIFI:
            return "no_wifi";
        case LinkState::WAITING:
            return "waiting";
        case LinkState::ACTIVE:
            return "active";
    }
    return "unknown";
}

void log_agent(uint32_t now, bool connected, const char* agent) {
    if (connected == g_agent_was_connected) {
        return;
    }
    g_agent_was_connected = connected;
    if (connected) {
        Serial.printf("{\"t\":%lu,\"ev\":\"agent_up\",\"agent\":\"%s\"}\n", ul(now), agent);
    } else {
        Serial.printf("{\"t\":%lu,\"ev\":\"agent_down\"}\n", ul(now));
    }
}

void log_udp_first(uint32_t now) {
    UdpFirstPacket first;
    if (udp_link_take_first(first)) {
        Serial.printf("{\"t\":%lu,\"ev\":\"udp_first\",\"from\":\"%s\",\"seq\":%lu}\n", ul(now),
                      first.from.toString().c_str(), ul(first.seq));
    }
}

void log_watchdog(uint32_t now) {
    bool pending = false;
    uint8_t mask = 0;
    uint32_t age = 0;
    shared::with_state([&](CommandState&, MotorReport& report) {
        pending = report.watchdog_pending;
        mask = report.stale_mask;
        age = report.stale_age_ms;
        report.watchdog_pending = false;
    });
    if (!pending) {
        return;
    }
    Serial.printf("{\"t\":%lu,\"ev\":\"watchdog\",\"wheels\":[", ul(now));
    bool first = true;
    for (size_t w = 0; w < WHEEL_COUNT; ++w) {
        if (mask & (1u << w)) {
            Serial.printf("%s\"%s\"", first ? "" : ",", WHEEL_NAMES[w]);
            first = false;
        }
    }
    Serial.printf("],\"age_ms\":%lu}\n", ul(age));
}

/** `ros_hz` is messages per wheel topic: four topics arrive per laptop tick. */
void log_status(uint32_t now) {
    const uint32_t elapsed = now - g_last_status;
    if (elapsed < STATUS_EVERY_MS) {
        return;
    }
    g_last_status = now;
    CommandState state;
    MotorReport report;
    shared::with_state([&](CommandState& s, MotorReport& r) {
        state = s;
        report = r;
        s.ros_rx = 0;
        s.udp_rx = 0;
    });
    const uint32_t ros_hz = state.ros_rx * 1000 / elapsed / WHEEL_COUNT;
    const uint32_t udp_hz = state.udp_rx * 1000 / elapsed;
    if (state.ros_rx > 0 && state.udp_rx > 0) {
        Serial.printf("{\"t\":%lu,\"ev\":\"both_transports\"}\n", ul(now));
    }
    int16_t wheels[WHEEL_COUNT];
    for (size_t w = 0; w < WHEEL_COUNT; ++w) {
        wheels[w] = fresh(state.slots[w], now) ? state.slots[w].value : 0;
    }
    const LinkState link = link_state(shared::wifi_up.load(), any_fresh(state.slots, now));
    Serial.printf("{\"t\":%lu,\"ev\":\"status\",\"link\":\"%s\",\"ros_hz\":%lu,\"udp_hz\":%lu,"
                  "\"wheels\":[%d,%d,%d,%d],\"ch\":[",
                  ul(now), link_name(link), ul(ros_hz), ul(udp_hz), wheels[0], wheels[1], wheels[2], wheels[3]);
    for (size_t c = 0; c < report.n_channels; ++c) {
        Serial.printf("%s%d", c == 0 ? "" : ",", report.channels[c]);
    }
    Serial.printf("],\"drop_seq\":%lu,\"drop_bad\":%lu,\"wd\":%lu}\n", ul(state.udp_dropped_seq),
                  ul(state.udp_dropped_bad), ul(state.watchdog_trips));
}

}

void diag_boot(const char* fw, size_t channels, uint32_t pwm_hz) {
    Serial.printf("{\"t\":%lu,\"ev\":\"boot\",\"fw\":\"%s\",\"channels\":%u,\"pwm_hz\":%lu}\n", ul(millis()), fw,
                  static_cast<unsigned>(channels), ul(pwm_hz));
}

void diag_wifi_up(const IPAddress& ip, int32_t rssi) {
    Serial.printf("{\"t\":%lu,\"ev\":\"wifi_up\",\"ip\":\"%s\",\"rssi\":%ld}\n", ul(millis()), ip.toString().c_str(),
                  static_cast<long>(rssi));
}

void diag_wifi_down() {
    Serial.printf("{\"t\":%lu,\"ev\":\"wifi_down\"}\n", ul(millis()));
}

void diag_step(uint32_t now, bool agent_connected, const char* agent) {
    log_agent(now, agent_connected, agent);
    log_udp_first(now);
    log_watchdog(now);
    log_status(now);
}
