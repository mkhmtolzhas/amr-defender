#pragma once

#include <wheel_core/command.h>
#include <wheel_core/types.h>

namespace wheel_core {

struct BridgeLevels {
    uint8_t a;
    uint8_t b;
};

/**
 * Levels for the two IN pins of a bridge without enable: PWM on one input with the other low
 * drives, both high brakes. Keeping the idle input low avoids the inverted-duty case of
 * "direction on IN_b" schemes (research R4).
 */
BridgeLevels channel_output(int16_t v);

/**
 * Channel command = mean of sign * value over the wheels wired to it, truncated toward zero; a
 * wheel without a fresh value counts as 0. With the two motors of a pair wired in opposite
 * polarity this is the least-squares projection of the four wheel commands onto what the wiring
 * can do (FR-002a).
 */
void mix(const ChannelSpec* channels, size_t n, const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now,
         int16_t* out);

template <size_t N>
void mix(const ChannelTable<N>& table, const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now,
         int16_t (&out)[N]) {
    mix(table.channels, N, slots, now, out);
}

struct StaleReport {
    uint8_t channels_tripped = 0;
    uint8_t wheel_mask = 0;
    uint32_t oldest_age_ms = 0;
};

/**
 * A channel trips when it was driving and now outputs 0 while one of its wheels has expired; a
 * commanded zero or a dropped transport is not a watchdog trip.
 */
StaleReport stale_trips(const ChannelSpec* channels, size_t n, const int16_t* prev, const int16_t* out,
                        const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now);

template <size_t N>
constexpr bool each_wheel_once(const ChannelTable<N>& table) {
    uint8_t seen[WHEEL_COUNT] = {};
    for (size_t c = 0; c < N; ++c) {
        const ChannelSpec& ch = table.channels[c];
        for (uint8_t k = 0; k < ch.n_terms && k < 2; ++k) {
            ++seen[static_cast<size_t>(ch.terms[k].wheel)];
        }
    }
    for (uint8_t count : seen) {
        if (count != 1) {
            return false;
        }
    }
    return true;
}

template <size_t N>
constexpr bool signs_valid(const ChannelTable<N>& table) {
    for (size_t c = 0; c < N; ++c) {
        const ChannelSpec& ch = table.channels[c];
        for (uint8_t k = 0; k < ch.n_terms && k < 2; ++k) {
            if (ch.terms[k].sign != 1 && ch.terms[k].sign != -1) {
                return false;
            }
        }
    }
    return true;
}

template <size_t N>
constexpr bool term_counts_valid(const ChannelTable<N>& table) {
    for (size_t c = 0; c < N; ++c) {
        if (table.channels[c].n_terms < 1 || table.channels[c].n_terms > 2) {
            return false;
        }
    }
    return true;
}

template <size_t N>
constexpr bool pins_unique(const ChannelTable<N>& table, uint8_t led_pin) {
    uint8_t pins[2 * N + 1] = {};
    for (size_t c = 0; c < N; ++c) {
        pins[2 * c] = table.channels[c].pin_a;
        pins[2 * c + 1] = table.channels[c].pin_b;
    }
    pins[2 * N] = led_pin;
    for (size_t i = 0; i < 2 * N + 1; ++i) {
        for (size_t j = i + 1; j < 2 * N + 1; ++j) {
            if (pins[i] == pins[j]) {
                return false;
            }
        }
    }
    return true;
}

template <size_t N>
constexpr bool table_valid(const ChannelTable<N>& table, uint8_t led_pin) {
    return N >= 1 && N <= MAX_CHANNELS && term_counts_valid(table) && signs_valid(table) &&
           each_wheel_once(table) && pins_unique(table, led_pin);
}

}
