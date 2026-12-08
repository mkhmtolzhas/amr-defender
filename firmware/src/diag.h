#pragma once

#include <cstddef>
#include <cstdint>

#include <IPAddress.h>

/**
 * Serial log, one JSON object per line (contracts/diagnostics.md). Called only from the network
 * loop: the motor task never blocks on the UART, it only leaves counters and flags behind (FR-020).
 */
void diag_boot(const char* fw, size_t channels, uint32_t pwm_hz);
void diag_wifi_up(const IPAddress& ip, int32_t rssi);
void diag_wifi_down();
void diag_step(uint32_t now, bool agent_connected, const char* agent);
