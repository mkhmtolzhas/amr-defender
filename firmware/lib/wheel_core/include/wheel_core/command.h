#pragma once

#include <wheel_core/types.h>

namespace wheel_core {

int16_t clamp_pwm(int32_t raw);

/**
 * A slot counts only while its value is at most FRESH_MS old. `now` must be read after the slot
 * was copied, so that `now - received_ms` never wraps; unsigned arithmetic keeps it correct across
 * the 49-day rollover of millis().
 */
bool fresh(const WheelSlot& slot, uint32_t now);

bool any_fresh(const WheelSlot (&slots)[WHEEL_COUNT], uint32_t now);

/** Last accepted value wins regardless of transport (FR-013). */
void set(CommandState& state, Wheel wheel, int32_t raw, Source source, uint32_t now);

/** Forget every value that came from `source`: the agent or Wi-Fi is gone (FR-007, FR-017). */
void drop(CommandState& state, Source source);

/** A slot that held a value and outlived FRESH_MS, as opposed to one never set or dropped. */
bool expired(const WheelSlot& slot, uint32_t now);

}
