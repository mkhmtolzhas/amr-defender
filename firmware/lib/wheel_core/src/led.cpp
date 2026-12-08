#include <wheel_core/led.h>

namespace wheel_core {

namespace {

bool square(uint32_t now, uint32_t period_ms) {
    return now % period_ms < period_ms / 2;
}

}

LinkState link_state(bool wifi_up, bool any_fresh) {
    if (!wifi_up) {
        return LinkState::NO_WIFI;
    }
    return any_fresh ? LinkState::ACTIVE : LinkState::WAITING;
}

bool led_on(LinkState state, uint32_t now) {
    switch (state) {
        case LinkState::NO_WIFI:
            return square(now, 200);
        case LinkState::WAITING:
            return square(now, 1000);
        case LinkState::ACTIVE:
            return true;
    }
    return false;
}

}
