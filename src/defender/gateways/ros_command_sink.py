"""Four `std_msgs/Int32` topics, one per wheel (contracts/ros-topics.md → Выходы)."""

from typing import Any

from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32

from defender.entities.decision import WheelCommand
from defender.gateways.command_sink import CommandSink

WHEELS = ("fl", "fr", "rl", "rr")


class RosCommandSink(CommandSink):
    """RELIABLE depth 1 matches both RELIABLE and BEST_EFFORT subscribers on the ESP32."""

    def __init__(self, *, node: Any, topic_prefix: str) -> None:
        self._node = node
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self._publishers = [
            node.create_publisher(Int32, f"{topic_prefix}{name}", qos) for name in WHEELS
        ]

    def send(self, command: WheelCommand) -> None:
        for publisher, value in zip(
            self._publishers, (command.fl, command.fr, command.rl, command.rr), strict=True
        ):
            publisher.publish(Int32(data=int(value)))

    def close(self) -> None:
        for publisher in self._publishers:
            self._node.destroy_publisher(publisher)
        self._publishers = []
