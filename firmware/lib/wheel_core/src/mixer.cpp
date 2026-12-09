#include <wheel_core/mixer.h>

namespace wheel_core {

BridgeLevels channel_output(int16_t v) {
    if (v > 0) {
        return {static_cast<uint8_t>(v), 0};
    }
    if (v < 0) {
        return {0, static_cast<uint8_t>(-v)};
    }
    return {static_cast<uint8_t>(PWM_MAX), static_cast<uint8_t>(PWM_MAX)};
}

EnabledLevels enabled_output(int16_t v) {
    if (v > 0) {
        return {true, false, static_cast<uint8_t>(v)};
    }
    if (v < 0) {
        return {false, true, static_cast<uint8_t>(-v)};
    }
    return {true, true, static_cast<uint8_t>(PWM_MAX)};
}

void mix(const ChannelSpec* channels, size_t n, const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now,
         int16_t* out) {
    for (size_t c = 0; c < n; ++c) {
        const ChannelSpec& ch = channels[c];
        int32_t sum = 0;
        for (uint8_t k = 0; k < ch.n_terms; ++k) {
            const WheelSlot& slot = slots[static_cast<size_t>(ch.terms[k].wheel)];
            if (fresh(slot, now)) {
                sum += ch.terms[k].sign * slot.value;
            }
        }
        out[c] = clamp_pwm(sum / ch.n_terms);
    }
}

StaleReport stale_trips(const ChannelSpec* channels, size_t n, const int16_t* prev, const int16_t* out,
                        const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now) {
    StaleReport report;
    for (size_t w = 0; w < WHEEL_COUNT; ++w) {
        if (expired(slots[w], now)) {
            report.wheel_mask |= static_cast<uint8_t>(1u << w);
            const uint32_t age = now - slots[w].received_ms;
            if (age > report.oldest_age_ms) {
                report.oldest_age_ms = age;
            }
        }
    }
    for (size_t c = 0; c < n; ++c) {
        if (prev[c] == 0 || out[c] != 0) {
            continue;
        }
        const ChannelSpec& ch = channels[c];
        for (uint8_t k = 0; k < ch.n_terms; ++k) {
            if (report.wheel_mask & (1u << static_cast<size_t>(ch.terms[k].wheel))) {
                ++report.channels_tripped;
                break;
            }
        }
    }
    return report;
}

}
