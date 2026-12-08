#pragma once

#include <cstdint>

#include <wheel_core/mixer.h>
#include <wheel_core/types.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Скопируйте include/secrets.example.h в include/secrets.h и впишите сеть и IP агента"
#endif

static_assert(sizeof(WIFI_SSID) > 1, "WIFI_SSID в include/secrets.h пуст");

namespace cfg {

using wheel_core::ChannelTable;
using wheel_core::Wheel;

constexpr const char* FW_VERSION = "0.1.0";

constexpr uint8_t LED_PIN = 2;

constexpr ChannelTable<2> CHANNELS{{
    {26, 27, {{Wheel::FL, -1}, {Wheel::FR, +1}}, 2},
    {33, 25, {{Wheel::RL, +1}, {Wheel::RR, -1}}, 2},
}};

constexpr uint32_t MOTOR_PERIOD_MS = 5;
constexpr uint32_t PWM_FREQ_HZ = 1000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint16_t UDP_PORT = 4210;
constexpr const char* TOPIC_PREFIX = "/defender/cmd_pwm_";

static_assert(wheel_core::term_counts_valid(CHANNELS), "каждый канал ведёт 1 или 2 колеса");
static_assert(wheel_core::signs_valid(CHANNELS), "знак колеса в таблице — только +1 или -1");
static_assert(wheel_core::each_wheel_once(CHANNELS), "каждое колесо должно стоять в таблице ровно один раз");
static_assert(wheel_core::pins_unique(CHANNELS, LED_PIN), "пины каналов и светодиода не должны повторяться");
static_assert(CHANNELS.size <= wheel_core::MAX_CHANNELS, "не больше 4 каналов");
static_assert(PWM_BITS == 8, "контракт 001: 8-битный ШИМ, |value| <= 255");

}
