#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>

#include <cstdio>

#include <wheel_core/command.h>

#include "config.h"
#include "diag.h"
#include "motors.h"
#include "ros_link.h"
#include "shared_state.h"
#include "udp_link.h"

namespace {

bool g_wifi_was_up = false;
char g_agent[24];

void forget_all_wheels() {
    shared::with_state([](wheel_core::CommandState& state, MotorReport&) {
        wheel_core::drop(state, wheel_core::Source::ROS);
        wheel_core::drop(state, wheel_core::Source::UDP);
    });
    shared::notify_motors();
}

void on_wifi_change(bool up) {
    shared::wifi_up.store(up);
    if (up) {
        udp_link_begin(cfg::UDP_PORT);
        diag_wifi_up(WiFi.localIP(), WiFi.RSSI());
    } else {
        forget_all_wheels();
        ros_link_reset();
        diag_wifi_down();
    }
}

}

/**
 * Order matters: the bridge inputs are pulled low and the motor task is running before Serial and
 * long before Wi-Fi, so the wheels are held and the LED blinks while the micro-ROS transport blocks
 * on connecting (research R3, R8, R10). Modem sleep is switched off once the transport has started
 * Wi-Fi: with it on, packets wait for the next beacon and arrive 100–300 ms late in bursts, which
 * trips the 250 ms watchdog mid-command and fails the agent ping (seen on the robot, 2026-12-08).
 */
void setup() {
    motors_init_pins(cfg::CHANNELS.channels, cfg::CHANNELS.size);
    motors_init_pwm(cfg::PWM_FREQ_HZ, cfg::PWM_BITS);
    motors_init_led(cfg::LED_PIN);
    motors_start(cfg::MOTOR_PERIOD_MS);

    Serial.begin(115200);
    diag_boot(cfg::FW_VERSION, cfg::CHANNELS.size, cfg::PWM_FREQ_HZ);

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
#ifdef STATIC_IP
    WiFi.config(IPAddress(STATIC_IP), IPAddress(GATEWAY), IPAddress(SUBNET));
#endif
    const IPAddress agent_ip(AGENT_IP);
    std::snprintf(g_agent, sizeof(g_agent), "%s:%u", agent_ip.toString().c_str(), static_cast<unsigned>(AGENT_PORT));
    ros_link_init(cfg::TOPIC_PREFIX, cfg::ROS_NODE_NAME);
    set_microros_wifi_transports(const_cast<char*>(WIFI_SSID), const_cast<char*>(WIFI_PASSWORD), agent_ip,
                                 AGENT_PORT);
    WiFi.setSleep(false);
}

void loop() {
    const bool up = WiFi.status() == WL_CONNECTED;
    if (up != g_wifi_was_up) {
        g_wifi_was_up = up;
        on_wifi_change(up);
    }
    const uint32_t now = millis();
    if (up) {
        ros_link_step(now);
        udp_link_step();
    }
    diag_step(now, ros_link_connected(), g_agent);
    vTaskDelay(1);
}
