#include "ros_link.h"

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/int32.h>

#include <cstdio>

#include <wheel_core/command.h>

#include "shared_state.h"

using namespace wheel_core;

namespace {

enum class AgentState : uint8_t { WAITING, AVAILABLE, CONNECTED, DISCONNECTED };

constexpr const char* SUFFIXES[WHEEL_COUNT] = {"fl", "fr", "rl", "rr"};
/**
 * Commands arriving within the last second already prove the session is alive, so the agent is
 * pinged only in silence. A ping blocks this loop and a phone hotspot sometimes answers in more
 * than 50 ms: pinging under traffic delayed commands, and a strict ping dropped a healthy session
 * between test pulses (robot, 2026-12-08). The wheels never depend on this: the motor task stops
 * them 250 ms after the last command.
 */
constexpr uint32_t WAITING_PING_EVERY_MS = 500;
constexpr uint32_t CONNECTED_PING_EVERY_MS = 1000;
constexpr int WAITING_PING_TIMEOUT_MS = 50;
constexpr int CONNECTED_PING_TIMEOUT_MS = 100;
constexpr uint8_t CONNECTED_PING_ATTEMPTS = 3;

AgentState g_state = AgentState::WAITING;
uint32_t g_last_ping = 0;
uint32_t g_last_rx = 0;
char g_topics[WHEEL_COUNT][48];

rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
const char* g_node_name = "defender_wheels";
rcl_subscription_t g_subs[WHEEL_COUNT];
std_msgs__msg__Int32 g_msgs[WHEEL_COUNT];
rclc_executor_t g_executor;
bool g_support_ready = false;

/** Teardown runs against an agent that may already be gone, so individual failures carry no information. */
void ignore(rcl_ret_t) {}

void on_wheel(const void* msgin, void* context) {
    const auto* msg = static_cast<const std_msgs__msg__Int32*>(msgin);
    const auto wheel = static_cast<Wheel>(reinterpret_cast<uintptr_t>(context));
#ifdef LATENCY_PROBE_PIN
    digitalWrite(LATENCY_PROBE_PIN, HIGH);
#endif
    const uint32_t now = millis();
    g_last_rx = now;
    shared::with_state([&](CommandState& state, MotorReport&) {
        set(state, wheel, msg->data, Source::ROS, now);
        ++state.ros_rx;
    });
    shared::notify_motors();
}

/**
 * Tears down whatever create_entities() managed to build. The session timeout is zeroed first so a
 * vanished agent does not block the loop on destroy requests it will never answer.
 */
void destroy_entities() {
    if (!g_support_ready) {
        return;
    }
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    for (rcl_subscription_t& sub : g_subs) {
        ignore(rcl_subscription_fini(&sub, &g_node));
    }
    ignore(rclc_executor_fini(&g_executor));
    ignore(rcl_node_fini(&g_node));
    ignore(rclc_support_fini(&g_support));
    g_support_ready = false;
}

bool create_entities() {
    g_allocator = rcl_get_default_allocator();
    g_node = rcl_get_zero_initialized_node();
    g_executor = rclc_executor_get_zero_initialized_executor();
    for (rcl_subscription_t& sub : g_subs) {
        sub = rcl_get_zero_initialized_subscription();
    }
    if (rclc_support_init(&g_support, 0, nullptr, &g_allocator) != RCL_RET_OK) {
        return false;
    }
    g_support_ready = true;
    if (rclc_node_init_default(&g_node, g_node_name, "", &g_support) != RCL_RET_OK) {
        return false;
    }
    const auto* type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32);
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        if (rclc_subscription_init_best_effort(&g_subs[i], &g_node, type, g_topics[i]) != RCL_RET_OK) {
            return false;
        }
    }
    if (rclc_executor_init(&g_executor, &g_support.context, WHEEL_COUNT, &g_allocator) != RCL_RET_OK) {
        return false;
    }
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        void* context = reinterpret_cast<void*>(static_cast<uintptr_t>(i));
        if (rclc_executor_add_subscription_with_context(&g_executor, &g_subs[i], &g_msgs[i], &on_wheel, context,
                                                        ON_NEW_DATA) != RCL_RET_OK) {
            return false;
        }
    }
    return true;
}

void forget_ros_wheels() {
    shared::with_state([](CommandState& state, MotorReport&) { drop(state, Source::ROS); });
    shared::notify_motors();
}

}

void ros_link_init(const char* topic_prefix, const char* node_name) {
    g_node_name = node_name;
    for (size_t i = 0; i < WHEEL_COUNT; ++i) {
        std::snprintf(g_topics[i], sizeof(g_topics[i]), "%s%s", topic_prefix, SUFFIXES[i]);
        std_msgs__msg__Int32__init(&g_msgs[i]);
    }
}

void ros_link_step(uint32_t now) {
    switch (g_state) {
        case AgentState::WAITING:
            if (now - g_last_ping >= WAITING_PING_EVERY_MS) {
                g_last_ping = now;
                if (rmw_uros_ping_agent(WAITING_PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
                    g_state = AgentState::AVAILABLE;
                }
            }
            break;
        case AgentState::AVAILABLE:
            if (create_entities()) {
                g_state = AgentState::CONNECTED;
                g_last_ping = now;
            } else {
                destroy_entities();
                g_state = AgentState::WAITING;
            }
            break;
        case AgentState::CONNECTED:
            if (static_cast<int32_t>(now - g_last_rx) < static_cast<int32_t>(CONNECTED_PING_EVERY_MS)) {
                g_last_ping = now;
            } else if (now - g_last_ping >= CONNECTED_PING_EVERY_MS) {
                g_last_ping = now;
                if (rmw_uros_ping_agent(CONNECTED_PING_TIMEOUT_MS, CONNECTED_PING_ATTEMPTS) != RMW_RET_OK) {
                    g_state = AgentState::DISCONNECTED;
                    break;
                }
            }
            (void)rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(1));
            break;
        case AgentState::DISCONNECTED:
            destroy_entities();
            forget_ros_wheels();
            g_state = AgentState::WAITING;
            break;
    }
}

void ros_link_reset() {
    destroy_entities();
    forget_ros_wheels();
    g_state = AgentState::WAITING;
}

bool ros_link_connected() {
    return g_state == AgentState::CONNECTED;
}
