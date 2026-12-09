"""Target pose for each mode. The heading always points the front at the ball when the ball is seen.

The heading is the bearing from the robot's current position, not from the target, so the robot
keeps facing the ball while it travels (FR-014).
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, replace

from defender.core.config import factory, get_config
from defender.entities.decision import ClearPhase, Mode, ModeState, Target
from defender.entities.field import Arc, FieldGeometry
from defender.entities.geometry import Vec2, heading_vector
from defender.entities.world import TrackedObject, WorldSnapshot
from defender.services.arc import ArcModel, get_arc_model
from defender.services.field_model import FieldModel, field_geometry, get_field_model
from defender.services.geometry import bearing
from defender.services.predictor import Predictor, get_predictor

RETURN_INSET = 0.01


class Behaviors(ABC):
    @abstractmethod
    def target_for(self, snapshot: WorldSnapshot, state: ModeState, arc: Arc) -> Target | None:
        """Target for `state.mode`; None only in STOP. The caller clamps it to the allowed area."""
        raise NotImplementedError()


@dataclass(kw_only=True, frozen=True, slots=True)
class ClearPlan:
    push_direction: Vec2
    approach_point: Vec2


def clear_plan(field: FieldGeometry, ball: Vec2, standoff: float) -> ClearPlan:
    """Push away from the goal towards the nearer side wall; stand `standoff` behind the ball."""
    side = 1.0 if ball.y >= 0.0 else -1.0
    push = (field.inward + Vec2(x=0.0, y=side)).unit()
    return ClearPlan(push_direction=push, approach_point=ball - push * standoff)


def ball_inside_arc(arc: Arc, ball: Vec2, robot_radius: float) -> bool:
    """The ball is closer to the goal centre than the body of a robot standing on the arc."""
    return (ball - arc.center).norm() < arc.radius + robot_radius


class DefenseBehaviors(Behaviors):
    def __init__(
        self,
        *,
        field: FieldGeometry,
        field_model: FieldModel,
        arc_model: ArcModel,
        predictor: Predictor,
        clear_standoff: float,
        push_distance: float,
        return_inset: float,
    ) -> None:
        self._field = field
        self._zone = field_model
        self._arc = arc_model
        self._predictor = predictor
        self._standoff = clear_standoff
        self._push_distance = push_distance
        self._return_inset = return_inset

    def target_for(self, snapshot: WorldSnapshot, state: ModeState, arc: Arc) -> Target | None:
        target = self._target(snapshot, state, arc)
        ball = snapshot.ball
        if target is None or ball is None or state.clear_phase is ClearPhase.PUSH:
            return target
        if ball_inside_arc(arc, ball.position, self._field.robot_radius):
            return replace(target, keep_clear_of=ball.position)
        return target

    def _target(self, snapshot: WorldSnapshot, state: ModeState, arc: Arc) -> Target | None:
        robot, ball = snapshot.robot, snapshot.ball
        if state.mode is Mode.STOP or robot is None:
            return None
        if state.mode is Mode.HOME or ball is None:
            return Target(
                position=self._arc.point_at(arc, 0.0),
                heading=self._field.inward.angle(),
                source=Mode.HOME,
            )
        face = bearing(robot.position, ball.position)
        match state.mode:
            case Mode.RETURN_INSIDE:
                return Target(
                    position=self._zone.clamp_point(robot.position, inset=self._return_inset),
                    heading=face,
                    source=Mode.RETURN_INSIDE,
                )
            case Mode.INTERCEPT:
                return self._intercept(robot, ball, arc, face)
            case Mode.RECOVER:
                return Target(
                    position=self._arc.nearest(arc, robot.position),
                    heading=face,
                    source=Mode.RECOVER,
                )
            case Mode.BLOCK_HITTER:
                return self._block_hitter(snapshot, robot, ball, arc, face)
            case Mode.CLEAR:
                return self._clear(state, robot, ball, arc, face)
            case _:
                return self._shadow(robot, ball, arc, face, Mode.SHADOW)

    def _shadow(
        self, robot: TrackedObject, ball: TrackedObject, arc: Arc, face: float, source: Mode
    ) -> Target:
        if ball_inside_arc(arc, ball.position, self._field.robot_radius):
            return Target(
                position=self._arc.nearest(arc, robot.position),
                heading=face,
                source=source,
                hold_position=True,
            )
        return Target(
            position=self._arc.shadow(arc, ball.position),
            heading=face,
            source=source,
            follow_arc=True,
        )

    def _intercept(
        self, robot: TrackedObject, ball: TrackedObject, arc: Arc, face: float
    ) -> Target:
        plan = self._predictor.interception(ball, robot.position, arc)
        if plan is None or not plan.reachable:
            return Target(
                position=robot.position, heading=face, source=Mode.INTERCEPT, hold_position=True
            )
        return Target(position=plan.point, heading=face, source=Mode.INTERCEPT)

    def _block_hitter(
        self,
        snapshot: WorldSnapshot,
        robot: TrackedObject,
        ball: TrackedObject,
        arc: Arc,
        face: float,
    ) -> Target:
        hitter = snapshot.hitter
        if hitter is None:
            return self._shadow(robot, ball, arc, face, Mode.BLOCK_HITTER)
        point = self._arc.intersect_ray(arc, ball.position, heading_vector(hitter.pose.theta))
        if point is None:
            return self._shadow(robot, ball, arc, face, Mode.BLOCK_HITTER)
        return Target(position=point, heading=face, source=Mode.BLOCK_HITTER, follow_arc=True)

    def _clear(
        self, state: ModeState, robot: TrackedObject, ball: TrackedObject, arc: Arc, face: float
    ) -> Target:
        plan = clear_plan(self._field, ball.position, self._standoff)
        push_heading = plan.push_direction.angle()
        match state.clear_phase:
            case ClearPhase.PUSH:
                origin = state.clear_push_origin or robot.position
                return Target(
                    position=origin + plan.push_direction * self._push_distance,
                    heading=push_heading,
                    source=Mode.CLEAR,
                )
            case ClearPhase.RETREAT:
                return Target(
                    position=self._arc.nearest(arc, robot.position), heading=face, source=Mode.CLEAR
                )
            case _:
                heading = push_heading if _near(robot.position, plan.approach_point, 0.08) else face
                return Target(position=plan.approach_point, heading=heading, source=Mode.CLEAR)


def _near(a: Vec2, b: Vec2, distance: float) -> bool:
    return (a - b).norm() <= distance


def clear_standoff(robot_radius: float, ball_clearance: float) -> float:
    """Distance from the ball centre to the robot centre when lined up for a push."""
    return robot_radius + ball_clearance + 0.02


@factory
def get_behaviors() -> Behaviors:
    c = get_config()
    return DefenseBehaviors(
        field=field_geometry(),
        field_model=get_field_model(),
        arc_model=get_arc_model(),
        predictor=get_predictor(),
        clear_standoff=clear_standoff(c.robot.radius, c.modes.shadow.ball_clearance),
        push_distance=c.modes.clear.push_distance,
        return_inset=return_inset(c.motion.drive, c.motion.transit_exit),
    )


def return_inset(drive: str, transit_exit: float) -> float:
    """How deep inside the zone RETURN_INSIDE aims.

    The strafe and tank chassis stop up to `transit_exit` short of a goal they reach in transit,
    so the goal sits deeper than that; otherwise the robot would face the ball just outside.
    """
    return RETURN_INSET + (0.0 if drive == "holonomic" else transit_exit)
