"""What the controller knows about the field at one instant."""

from dataclasses import dataclass
from enum import StrEnum

from defender.entities.geometry import Pose, Vec2


class ObjectKind(StrEnum):
    BALL = "ball"
    ROBOT = "robot"
    HITTER = "hitter"


@dataclass(kw_only=True, frozen=True, slots=True)
class TrackedObject:
    """A filtered object. The tracker hands out only fresh, valid objects; stale ones are None."""

    pose: Pose
    velocity: Vec2
    angular_velocity: float
    stamp: float
    valid: bool = True

    def age(self, now: float) -> float:
        return now - self.stamp

    @property
    def position(self) -> Vec2:
        return self.pose.position

    def speed(self) -> float:
        return self.velocity.norm()


@dataclass(kw_only=True, frozen=True, slots=True)
class WorldSnapshot:
    """`robot.pose` is the body centre with the front-facing heading, not the raw blue disc."""

    now: float
    ball: TrackedObject | None
    robot: TrackedObject | None
    hitter: TrackedObject | None
