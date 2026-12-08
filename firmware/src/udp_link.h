#pragma once

#include <cstdint>

#include <IPAddress.h>

struct UdpFirstPacket {
    IPAddress from;
    uint32_t seq;
};

/** (Re)opens the socket; called on every Wi-Fi up transition, because the old socket dies with the link. */
void udp_link_begin(uint16_t port);

/** Drains every queued datagram so the queue never grows behind a slow loop (FR-008…FR-011). */
void udp_link_step();

/** The first packet accepted after a silence, once, for the `udp_first` log event. */
bool udp_link_take_first(UdpFirstPacket& out);
