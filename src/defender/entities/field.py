"""Field and arc geometry. All derived points are in the field frame."""

from dataclasses import dataclass

from defender.entities.geometry import Vec2


@dataclass(kw_only=True, frozen=True, slots=True)
class FieldGeometry:
    length: float
    width: float
    own_goal_side: int
    goal_width: float
    wall_margin: float
    post_margin: float
    robot_radius: float
    defense_zone_depth: float

    @property
    def goal_center(self) -> Vec2:
        return Vec2(x=self.own_goal_side * self.length / 2.0, y=0.0)

    @property
    def inward(self) -> Vec2:
        """Unit vector from our goal line into the field."""
        return Vec2(x=float(-self.own_goal_side), y=0.0)

    @property
    def half_mouth(self) -> float:
        return self.goal_width / 2.0

    @property
    def posts(self) -> tuple[Vec2, Vec2]:
        gc = self.goal_center
        return Vec2(x=gc.x, y=-self.half_mouth), Vec2(x=gc.x, y=self.half_mouth)

    def depth(self, point: Vec2) -> float:
        """Distance in front of our goal line; negative behind it."""
        return (point - self.goal_center).dot(self.inward)


@dataclass(kw_only=True, frozen=True, slots=True)
class Arc:
    """The defence semicircle around the goal centre; `radius` stays within [r_min, r_max]."""

    center: Vec2
    radius: float
    r_min: float
    r_max: float
    lateral_limit: float
