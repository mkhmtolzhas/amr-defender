#pragma once

#include <cstddef>
#include <cstdint>

namespace wheel_core {

constexpr uint32_t FRESH_MS = 250;
constexpr int16_t PWM_MAX = 255;
constexpr size_t WHEEL_COUNT = 4;
constexpr size_t MAX_CHANNELS = 4;
constexpr uint8_t NO_PIN = 0xFF;

/** Order matches the datagram `D <seq> <fl> <fr> <rl> <rr>` and the `cmd_pwm_{fl,fr,rl,rr}` topics. */
enum class Wheel : uint8_t { FL, FR, RL, RR };

enum class Source : uint8_t { NONE, ROS, UDP };

struct WheelSlot {
    int16_t value = 0;
    uint32_t received_ms = 0;
    Source source = Source::NONE;
};

struct CommandState {
    WheelSlot slots[WHEEL_COUNT];
    uint32_t ros_rx = 0;
    uint32_t udp_rx = 0;
    uint32_t udp_dropped_seq = 0;
    uint32_t udp_dropped_bad = 0;
    uint32_t watchdog_trips = 0;
};

/** One motor on a bridge channel; `sign` is the polarity it is wired with (+1 or -1). */
struct ChannelTerm {
    Wheel wheel;
    int8_t sign;
};

/**
 * One H-bridge channel. Without `pin_en` (a driver without enable pins) PWM goes straight to the
 * two IN pins. With it (L298N: ENA/ENB) PWM goes to EN and `pin_a`/`pin_b` only set direction.
 */
struct ChannelSpec {
    uint8_t pin_a;
    uint8_t pin_b;
    ChannelTerm terms[2];
    uint8_t n_terms;
    uint8_t pin_en = NO_PIN;
};

template <size_t N>
struct ChannelTable {
    ChannelSpec channels[N];
    static constexpr size_t size = N;
};

struct UdpState {
    bool has_last = false;
    uint32_t last_seq = 0;
    uint32_t last_ms = 0;
};

struct UdpPacket {
    uint32_t seq = 0;
    int32_t values[WHEEL_COUNT] = {};
};

enum class LinkState : uint8_t { NO_WIFI, WAITING, ACTIVE };

}
