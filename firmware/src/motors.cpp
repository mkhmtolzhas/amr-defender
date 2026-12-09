#include "motors.h"

#include <Arduino.h>

#include <wheel_core/command.h>
#include <wheel_core/led.h>
#include <wheel_core/mixer.h>

#include "shared_state.h"

using namespace wheel_core;

namespace {

const ChannelSpec* g_channels = nullptr;
size_t g_n = 0;
int16_t g_written[MAX_CHANNELS] = {};
int g_led_pin = -1;
uint32_t g_period_ms = 5;

uint8_t ledc_a(size_t c) {
    return static_cast<uint8_t>(2 * c);
}

uint8_t ledc_b(size_t c) {
    return static_cast<uint8_t>(2 * c + 1);
}

bool has_enable(size_t c) {
    return g_channels[c].pin_en != NO_PIN;
}

void write_bridge(size_t c, int16_t v) {
    if (has_enable(c)) {
        const EnabledLevels levels = enabled_output(v);
        ledcWrite(ledc_a(c), 0);  // EN low while the direction changes: no shoot-through
        digitalWrite(g_channels[c].pin_a, levels.a ? HIGH : LOW);
        digitalWrite(g_channels[c].pin_b, levels.b ? HIGH : LOW);
        ledcWrite(ledc_a(c), levels.en);
    } else {
        const BridgeLevels levels = channel_output(v);
        ledcWrite(ledc_a(c), levels.a);
        ledcWrite(ledc_b(c), levels.b);
    }
    g_written[c] = v;
}

void apply_channel(size_t c, int16_t v) {
    if (g_written[c] != v) {
        write_bridge(c, v);
    }
}

void publish_report(const int16_t* out, const StaleReport& stale) {
    shared::with_state([&](CommandState& state, MotorReport& report) {
        for (size_t c = 0; c < g_n; ++c) {
            report.channels[c] = out[c];
        }
        report.n_channels = static_cast<uint8_t>(g_n);
        if (stale.channels_tripped > 0) {
            state.watchdog_trips += stale.channels_tripped;
            report.watchdog_pending = true;
            report.stale_mask = stale.wheel_mask;
            report.stale_age_ms = stale.oldest_age_ms;
        }
    });
}

void motor_task(void*) {
    int16_t prev[MAX_CHANNELS] = {};
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(g_period_ms));
        const CommandState state = shared::snapshot();
        const uint32_t now = millis();
        int16_t out[MAX_CHANNELS] = {};
        mix(g_channels, g_n, state.slots, now, out);
        const StaleReport stale = stale_trips(g_channels, g_n, prev, out, state.slots, now);
        for (size_t c = 0; c < g_n; ++c) {
            apply_channel(c, out[c]);
            prev[c] = out[c];
        }
#ifdef LATENCY_PROBE_PIN
        digitalWrite(LATENCY_PROBE_PIN, LOW);
#endif
        publish_report(out, stale);
        if (g_led_pin >= 0) {
            const LinkState link = link_state(shared::wifi_up.load(), any_fresh(state.slots, now));
            digitalWrite(g_led_pin, led_on(link, now) ? HIGH : LOW);
        }
    }
}

}

void motors_init_pins(const ChannelSpec* channels, size_t n) {
    g_channels = channels;
    g_n = n;
    for (size_t c = 0; c < n; ++c) {
        pinMode(channels[c].pin_a, OUTPUT);
        digitalWrite(channels[c].pin_a, LOW);
        pinMode(channels[c].pin_b, OUTPUT);
        digitalWrite(channels[c].pin_b, LOW);
        if (channels[c].pin_en != NO_PIN) {
            pinMode(channels[c].pin_en, OUTPUT);
            digitalWrite(channels[c].pin_en, LOW);
        }
    }
#ifdef LATENCY_PROBE_PIN
    pinMode(LATENCY_PROBE_PIN, OUTPUT);
    digitalWrite(LATENCY_PROBE_PIN, LOW);
#endif
}

void motors_init_pwm(uint32_t pwm_hz, uint8_t pwm_bits) {
    for (size_t c = 0; c < g_n; ++c) {
        ledcSetup(ledc_a(c), pwm_hz, pwm_bits);
        if (has_enable(c)) {
            ledcAttachPin(g_channels[c].pin_en, ledc_a(c));  // IN pins stay plain GPIO
        } else {
            ledcSetup(ledc_b(c), pwm_hz, pwm_bits);
            ledcAttachPin(g_channels[c].pin_a, ledc_a(c));
            ledcAttachPin(g_channels[c].pin_b, ledc_b(c));
        }
        write_bridge(c, 0);
    }
}

void motors_init_led(uint8_t led_pin) {
    g_led_pin = led_pin;
    pinMode(led_pin, OUTPUT);
    digitalWrite(led_pin, LOW);
}

void motors_start(uint32_t period_ms) {
    g_period_ms = period_ms;
    TaskHandle_t task = nullptr;
    xTaskCreatePinnedToCore(motor_task, "motors", 4096, nullptr, 5, &task, 1);
    shared::set_motor_task(task);
}
