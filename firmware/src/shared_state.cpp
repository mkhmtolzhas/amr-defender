#include "shared_state.h"

namespace shared {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
wheel_core::CommandState commands;
MotorReport report;
std::atomic<bool> wifi_up{false};

namespace {
TaskHandle_t motor_task = nullptr;
}

wheel_core::CommandState snapshot() {
    wheel_core::CommandState copy;
    portENTER_CRITICAL(&mux);
    copy = commands;
    portEXIT_CRITICAL(&mux);
    return copy;
}

void set_motor_task(TaskHandle_t task) {
    motor_task = task;
}

void notify_motors() {
    if (motor_task != nullptr) {
        xTaskNotifyGive(motor_task);
    }
}

}
