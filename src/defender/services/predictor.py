"""Straight-line prediction of the ball against the goal mouth and the arc (FR-018 – FR-020).

Wall bounces are ignored: on a field this small a banked shot reaches the goal through a second,
straight leg that the predictor picks up a few frames after the bounce.
"""

from dataclasses import dataclass

from defender.core.config import factory, get_config
from defender.entities.field import Arc, FieldGeometry
from defender.entities.geometry import Vec2, heading_vector
from defender.entities.world import TrackedObject
from defender.services.arc import ArcModel, get_arc_model
from defender.services.field_model import field_geometry
from defender.services.geometry import ray_circle, ray_line_x

REACTION_S = 0.1


@dataclass(kw_only=True, frozen=True, slots=True)
class Threat:
    crossing: Vec2
    time_to_line: float
    speed: float


@dataclass(kw_only=True, frozen=True, slots=True)
class Interception:
    point: Vec2
    ball_time: float
    reachable: bool


class Predictor:
    def __init__(
        self,
        *,
        field: FieldGeometry,
        arc_model: ArcModel,
        horizon_s: float,
        robot_speed: float,
    ) -> None:
        self._field = field
        self._arc = arc_model
        self._horizon_s = horizon_s
        self._robot_speed = robot_speed

    def shot_on_goal(self, ball: TrackedObject, mouth_margin: float) -> Threat | None:
        """The ball reaches our goal line inside the mouth (± margin) within the horizon."""
        v = ball.velocity
        closing = -v.dot(self._field.inward)
        if closing <= 0.0 or self._field.depth(ball.position) < 0.0:
            return None
        hit = ray_line_x(ball.position, v, self._field.goal_center.x)
        if hit is None:
            return None
        t, crossing = hit
        if t > self._horizon_s or abs(crossing.y) > self._field.half_mouth + mouth_margin:
            return None
        return Threat(crossing=crossing, time_to_line=t, speed=v.norm())

    def interception(self, ball: TrackedObject, robot: Vec2, arc: Arc) -> Interception | None:
        """Where the ball path enters the arc and whether the robot gets there first."""
        for t in ray_circle(ball.position, ball.velocity, arc.center, arc.radius):
            point = ball.position + ball.velocity * t
            if self._field.depth(point) < 0.0:
                continue
            target = self._arc.nearest(arc, point)
            robot_time = (target - robot).norm() / self._robot_speed + REACTION_S
            return Interception(point=target, ball_time=t, reachable=robot_time <= t)
        return None

    def kick_line_in_mouth(self, ball: Vec2, heading: float, mouth_margin: float) -> bool:
        """A kick from the ball along `heading` would cross our goal line inside the mouth."""
        hit = ray_line_x(ball, heading_vector(heading), self._field.goal_center.x)
        return hit is not None and abs(hit[1].y) <= self._field.half_mouth + mouth_margin


@factory
def get_predictor() -> Predictor:
    c = get_config()
    return Predictor(
        field=field_geometry(),
        arc_model=get_arc_model(),
        horizon_s=c.modes.intercept.horizon_s,
        robot_speed=min(c.motion.v_max_forward, c.motion.v_max_lateral),
    )
