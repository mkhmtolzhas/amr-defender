#include <wheel_core/command.h>

namespace wheel_core {

int16_t clamp_pwm(int32_t raw) {
    if (raw > PWM_MAX) {
        return PWM_MAX;
    }
    if (raw < -PWM_MAX) {
        return -PWM_MAX;
    }
    return static_cast<int16_t>(raw);
}

bool fresh(const WheelSlot& slot, uint32_t now) {
    return slot.source != Source::NONE && now - slot.received_ms <= FRESH_MS;
}

bool expired(const WheelSlot& slot, uint32_t now) {
    return slot.source != Source::NONE && now - slot.received_ms > FRESH_MS;
}

bool any_fresh(const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now) {
    for (const WheelSlot& slot : slots) {
        if (fresh(slot, now)) {
            return true;
        }
    }
    return false;
}

void set(CommandState& state, Wheel wheel, int32_t raw, Source source, uint32_t now) {
    WheelSlot& slot = state.slots[static_cast<size_t>(wheel)];
    slot.value = clamp_pwm(raw);
    slot.received_ms = now;
    slot.source = source;
}

void drop(CommandState& state, Source source) {
    for (WheelSlot& slot : state.slots) {
        if (slot.source == source) {
            slot = WheelSlot{};
        }
    }
}

}
