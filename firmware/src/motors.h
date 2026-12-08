#pragma once

#include <cstddef>
#include <cstdint>

#include <wheel_core/types.h>

/** Drives every bridge input low before anything else runs, so the wheels cannot twitch at boot (FR-014). */
void motors_init_pins(const wheel_core::ChannelSpec* channels, size_t n);

/** One LEDC channel per IN pin (Arduino core 2.x API); every bridge starts braked. */
void motors_init_pwm(uint32_t pwm_hz, uint8_t pwm_bits);

void motors_init_led(uint8_t led_pin);

/**
 * Starts the only writer of the motor outputs. It wakes on every command and at least every
 * `period_ms`, so stale wheels are braked independently of Wi-Fi and micro-ROS (FR-015, FR-016).
 */
void motors_start(uint32_t period_ms);
