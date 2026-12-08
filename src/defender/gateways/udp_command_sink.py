"""Fallback transport without micro-ROS: `D <seq> <fl> <fr> <rl> <rr>\\n` per tick."""

import logging
import socket

from defender.entities.decision import WheelCommand
from defender.gateways.command_sink import CommandSink

log = logging.getLogger(__name__)


def encode(seq: int, command: WheelCommand) -> bytes:
    return f"D {seq} {command.fl} {command.fr} {command.rl} {command.rr}\n".encode("ascii")


class UdpCommandSink(CommandSink):
    def __init__(self, *, host: str, port: int) -> None:
        self._address = (host, port)
        self._socket: socket.socket | None = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._seq = 0
        self._failing = False

    def send(self, command: WheelCommand) -> None:
        if self._socket is None:
            return
        self._seq = (self._seq + 1) % 2**32
        try:
            self._socket.sendto(encode(self._seq, command), self._address)
        except OSError as exc:
            if not self._failing:
                log.warning("udp send failed", extra={"address": self._address, "error": str(exc)})
            self._failing = True
            return
        if self._failing:
            log.info("udp send recovered", extra={"address": self._address})
        self._failing = False

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None
