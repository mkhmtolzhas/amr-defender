"""The allowed area for the body centre and the zones the modes reason about (FR-011, FR-012).

In the goal frame the allowed area is a rectangle: depth in [robot_radius, defense_zone_depth]
in front of our goal line, lateral offset within the goal mouth plus `post_margin`, and never
closer to a side wall than `wall_margin + robot_radius`.
"""

from abc import ABC, abstractmethod
from dataclasses import replace

from defender.core.config import factory, get_config
from defender.entities.decision import Target
from defender.entities.field import FieldGeometry
from defender.entities.geometry import Vec2
from defender.services.geometry import clamp


class FieldModel(ABC):
    @abstractmethod
    def clamp(self, target: Target) -> Target:
        """The target moved to the nearest point of the allowed area."""
        raise NotImplementedError()

    @abstractmethod
    def clamp_point(self, point: Vec2, inset: float = 0.0) -> Vec2:
        """Nearest allowed point, `inset` metres inside the boundary."""
        raise NotImplementedError()

    @abstractmethod
    def outside_by(self, point: Vec2) -> float:
        """How far outside the allowed area the point is; <= 0 means inside."""
        raise NotImplementedError()

    @abstractmethod
    def in_defense_zone(self, point: Vec2) -> bool:
        """In front of our goal line, no deeper than `defense_zone_depth`."""
        raise NotImplementedError()

    @abstractmethod
    def goal_mouth(self) -> tuple[Vec2, Vec2]:
        """The two posts."""
        raise NotImplementedError()


class RectFieldModel(FieldModel):
    def __init__(self, *, field: FieldGeometry) -> None:
        self._field = field
        self._depth_min = field.robot_radius
        self._depth_max = field.defense_zone_depth
        self._lateral = allowed_lateral(field)

    def clamp(self, target: Target) -> Target:
        position = self.clamp_point(target.position)
        if position == target.position:
            return target
        return replace(target, position=position)

    def clamp_point(self, point: Vec2, inset: float = 0.0) -> Vec2:
        f = self._field
        depth = clamp(f.depth(point), self._depth_min + inset, self._depth_max - inset)
        lateral = clamp(point.y, -self._lateral + inset, self._lateral - inset)
        return Vec2(x=f.goal_center.x + f.inward.x * depth, y=lateral)

    def outside_by(self, point: Vec2) -> float:
        depth = self._field.depth(point)
        return max(self._depth_min - depth, depth - self._depth_max, abs(point.y) - self._lateral)

    def in_defense_zone(self, point: Vec2) -> bool:
        depth = self._field.depth(point)
        return (
            0.0 <= depth <= self._field.defense_zone_depth and abs(point.y) <= self._field.width / 2
        )

    def goal_mouth(self) -> tuple[Vec2, Vec2]:
        return self._field.posts


def allowed_lateral(field: FieldGeometry) -> float:
    """Half-width of the allowed area: the goal mouth plus margin, but never into a wall."""
    return min(
        field.half_mouth + field.post_margin,
        field.width / 2 - field.wall_margin - field.robot_radius,
    )


def field_geometry() -> FieldGeometry:
    """Composition helper for factories in the services layer."""
    c = get_config()
    return FieldGeometry(
        length=c.field.length,
        width=c.field.width,
        own_goal_side=c.field.own_goal_side,
        goal_width=c.field.goal_width,
        wall_margin=c.field.wall_margin,
        post_margin=c.field.post_margin,
        robot_radius=c.robot.radius,
        defense_zone_depth=c.field.defense_zone_depth,
    )


@factory
def get_field_model() -> FieldModel:
    return RectFieldModel(field=field_geometry())
