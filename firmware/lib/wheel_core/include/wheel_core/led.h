#pragma once

#include <wheel_core/types.h>

namespace wheel_core {

LinkState link_state(bool wifi_up, bool any_fresh);

/** No Wi-Fi blinks at 5 Hz, waiting at 1 Hz, active stays on (FR-019). */
bool led_on(LinkState state, uint32_t now);

}
