"""Where wheel commands go: four ROS topics, a UDP datagram or nowhere.

Semantics of the values: contracts/esp32-command.md.."""

from abc import ABC, abstractmethod
from typing import Any

from defender.core.config import factory, get_config
from defender.entities.decision import WheelCommand


class CommandSink(ABC):
    @abstractmethod
    def send(self, command: WheelCommand) -> None:
        """Deliver one tick's command; called every tick, zero commands included (heartbeat)."""
        raise NotImplementedError()

    @abstractmethod
    def close(self) -> None:
        """Release the transport; the caller sends the stop command before closing."""
        raise NotImplementedError()


@factory
def get_command_sink(node: Any) -> CommandSink:
    """`node` is the rclpy node owned by the handler; only the ROS transport uses it."""
    c = get_config()
    if c.output.transport == "udp":
        from defender.gateways.udp_command_sink import UdpCommandSink

        return UdpCommandSink(host=c.output.udp.host, port=c.output.udp.port)
    from defender.gateways.ros_command_sink import RosCommandSink

    return RosCommandSink(node=node, topic_prefix=c.output.topic_prefix)


@factory
def get_null_command_sink() -> CommandSink:
    from defender.gateways.null_command_sink import NullCommandSink

    return NullCommandSink()
