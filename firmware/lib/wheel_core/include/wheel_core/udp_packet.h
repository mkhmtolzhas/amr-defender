#pragma once

#include <wheel_core/types.h>

namespace wheel_core {

constexpr size_t UDP_MAX_LEN = 64;

/**
 * Strict parser for `D <seq> <fl> <fr> <rl> <rr>` with one optional trailing `\n`: single spaces,
 * `seq` in uint32, values in int32 (clamped later), nothing else. `out` is written only on success,
 * so a malformed packet can never half-apply (FR-011).
 */
bool parse(const char* buf, size_t len, UdpPacket& out);

/**
 * A packet is newer when `(seq - last) mod 2^32` lies in [1, 2^31) (FR-010). After FRESH_MS without
 * an accepted packet any `seq` is taken as the new origin, because the laptop restarts its counter
 * from 1 on every run (FR-012). Rejected packets do not move the silence clock.
 */
bool accept(UdpState& state, uint32_t seq, uint32_t now);

}
