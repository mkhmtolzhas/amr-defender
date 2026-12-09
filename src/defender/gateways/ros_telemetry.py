"""`<prefix>/state` (JSON decision record) and `<prefix>/target` (Pose2D).

The prefix is `ros.telemetry_prefix`, so two robots on one ROS graph publish apart.
"""

from typing import Any

from geometry_msgs.msg import Pose2D
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from defender.entities.decision import Decision
from defender.entities.world import WorldSnapshot
from defender.gateways.telemetry import TelemetrySink, serialize


class RosTelemetry(TelemetrySink):
    def __init__(
        self, *, node: Any, publish_state: bool, publish_target: bool, prefix: str = "/defender"
    ) -> None:
        self._node = node
        self._state = (
            node.create_publisher(
                String,
                f"{prefix}/state",
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
            )
            if publish_state
            else None
        )
        self._target = (
            node.create_publisher(
                Pose2D,
                f"{prefix}/target",
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
            )
            if publish_target
            else None
        )

    def emit(self, decision: Decision, snapshot: WorldSnapshot) -> None:
        if self._state is not None:
            self._state.publish(String(data=serialize(decision, snapshot)))
        if self._target is not None and decision.target is not None:
            t = decision.target
            self._target.publish(Pose2D(x=t.position.x, y=t.position.y, theta=t.heading))

    def close(self) -> None:
        for publisher in (self._state, self._target):
            if publisher is not None:
                self._node.destroy_publisher(publisher)
        self._state = self._target = None
