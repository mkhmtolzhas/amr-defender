"""Discards commands: replay and `--dry-run`."""

from defender.entities.decision import WheelCommand
from defender.gateways.command_sink import CommandSink


class NullCommandSink(CommandSink):
    def __init__(self) -> None:
        self.last: WheelCommand | None = None

    def send(self, command: WheelCommand) -> None:
        self.last = command

    def close(self) -> None:
        return None
