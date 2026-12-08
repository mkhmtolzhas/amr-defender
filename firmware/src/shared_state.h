#pragma once

#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <wheel_core/types.h>

/** What the motor task last wrote and whether a watchdog trip is waiting to be logged. */
struct MotorReport {
    int16_t channels[wheel_core::MAX_CHANNELS] = {};
    uint8_t n_channels = 0;
    bool watchdog_pending = false;
    uint8_t stale_mask = 0;
    uint32_t stale_age_ms = 0;
};

/**
 * State shared between the network loop and the motor task. Everything goes through one spinlock;
 * critical sections only copy a few dozen bytes, so neither side waits noticeably (research R3).
 */
namespace shared {

extern portMUX_TYPE mux;
extern wheel_core::CommandState commands;
extern MotorReport report;
extern std::atomic<bool> wifi_up;

template <class F>
void with_state(F&& f) {
    portENTER_CRITICAL(&mux);
    f(commands, report);
    portEXIT_CRITICAL(&mux);
}

wheel_core::CommandState snapshot();

void set_motor_task(TaskHandle_t task);

/** Wakes the motor task so a new command reaches the bridge without waiting for its period. */
void notify_motors();

}
