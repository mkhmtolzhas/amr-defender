#pragma once

#include <cstdint>

void ros_link_init(const char* topic_prefix, const char* node_name);

/**
 * One step of the agent state machine: ping while waiting, create the node and four best-effort
 * subscriptions when the agent answers, spin while connected, tear down and drop ROS wheels when a
 * ping fails (research R5, FR-007). Call only while Wi-Fi is up.
 */
void ros_link_step(uint32_t now);

/** Wi-Fi is gone: forget the session without waiting for the agent. */
void ros_link_reset();

bool ros_link_connected();
