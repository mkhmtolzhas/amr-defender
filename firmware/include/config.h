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

constexpr const char* FW_VERSION = "0.3.0-l298n";

constexpr uint8_t LED_PIN = 2;

// Второй робот: один L298N (ESP32 из проекта amr), mecanum, пары перёд/зад со встречным
// включением — робот едет вбок и крутится, «вперёд» гасится в ноль (motion.drive: strafe).
// Канал A: ENA 25 (ШИМ), IN1 13, IN2 14 → OUT1/OUT2 — передняя пара.
// Канал B: ENB 33 (ШИМ), IN3 27, IN4 26 → OUT3/OUT4 — задняя пара.
// Плюс канала (стенд 2026-12-09, провода красный-слева на обоих выходах): передняя пара —
// FL вперёд, FR назад; задняя — RR вперёд, RL назад. Знаки ниже переводят это в «FR/RL вперёд».
// Борта вместо пар («танк», вперёд + поворот): {13, 14, {{FR, +1}, {RR, +1}}, 2, 25},
// {27, 26, {{FL, +1}, {RL, +1}}, 2, 33} и motion.drive: tank.
constexpr ChannelTable<2> CHANNELS{{
    {13, 14, {{Wheel::FL, +1}, {Wheel::FR, -1}}, 2, 25},
    {27, 26, {{Wheel::RL, -1}, {Wheel::RR, +1}}, 2, 33},
}};

constexpr uint32_t MOTOR_PERIOD_MS = 5;
constexpr uint32_t PWM_FREQ_HZ = 1000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint16_t UDP_PORT = 4210;
constexpr const char* TOPIC_PREFIX = "/defender2/cmd_pwm_";  // второй робот: свои топики и узел
constexpr const char* ROS_NODE_NAME = "defender2_wheels";

static_assert(wheel_core::term_counts_valid(CHANNELS), "каждый канал ведёт 1 или 2 колеса");
static_assert(wheel_core::signs_valid(CHANNELS), "знак колеса в таблице — только +1 или -1");
static_assert(wheel_core::each_wheel_once(CHANNELS), "каждое колесо должно стоять в таблице ровно один раз");
static_assert(wheel_core::pins_unique(CHANNELS, LED_PIN), "пины каналов и светодиода не должны повторяться");
static_assert(wheel_core::enable_pins_consistent(CHANNELS), "EN задан либо у всех каналов, либо ни у одного");
static_assert(CHANNELS.size <= wheel_core::MAX_CHANNELS, "не больше 4 каналов");
static_assert(PWM_BITS == 8, "контракт 001: 8-битный ШИМ, |value| <= 255");

}
