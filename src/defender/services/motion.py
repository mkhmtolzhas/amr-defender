"""Target pose → body twist (research R9, R17, FR-014, FR-017).

On four independently driven mecanum wheels translation and rotation are independent. Near the
arc, `follow_arc` steers along the circle (tangential speed from the arc-length error plus a radial
pull) so the robot slides along the arc instead of cutting the chord through the goal area.

With one two-channel bridge the wheels are paired front/back and the chassis can only slide
sideways and turn (`motion.drive: strafe`); `StrafeController` reaches other goals side-on.
"""

import math
from abc import ABC, abstractmethod
from typing import Any

from defender.core.config import factory, get_config
from defender.entities.decision import BodyTwist, Target
from defender.entities.field import Arc
from defender.entities.geometry import ZERO, Vec2, v2, wrap_angle
from defender.entities.world import TrackedObject
from defender.services.arc import ArcModel, get_arc_model
from defender.services.geometry import angle_error, clamp

FOLLOW_ARC_BAND = 0.05
FLIP_GUARD = 0.85 * math.pi
CONE_EXIT_SHARE = 0.7
SIDE_HYSTERESIS = 0.5
# A goal off the drive axis and nearer than `transit_enter` is reached in transit once it has been
# there this long: the robot cannot drive to it otherwise and would stop short of it for good.
STALL_S = 0.5


class MotionController(ABC):
    @abstractmethod
    def command(self, robot: TrackedObject, target: Target, arc: Arc, dt: float) -> BodyTwist:
        """Body twist that moves the robot towards `target` within speed and acceleration limits."""
        raise NotImplementedError()

    @abstractmethod
    def reset(self) -> None:
        """Forget the previous command (after a stop) so acceleration limits start from rest."""
        raise NotImplementedError()


class HolonomicController(MotionController):
    def __init__(
        self,
        *,
        arc_model: ArcModel,
        v_max_forward: float,
        v_max_lateral: float,
        a_max: float,
        omega_max: float,
        kp_pos: float,
        kp_heading: float,
        kd_heading: float,
        heading_deadband: float,
        clearance: float,
    ) -> None:
        self._arc = arc_model
        self._v_forward = v_max_forward
        self._v_lateral = v_max_lateral
        self._a_max = a_max
        self._omega_max = omega_max
        self._kp_pos = kp_pos
        self._kp_heading = kp_heading
        self._kd_heading = kd_heading
        self._deadband = heading_deadband
        self._clearance = clearance
        self._last_body = ZERO
        self._last_turn = 0.0

    def reset(self) -> None:
        self._last_body = ZERO
        self._last_turn = 0.0

    def command(self, robot: TrackedObject, target: Target, arc: Arc, dt: float) -> BodyTwist:
        theta = robot.pose.theta
        body = self._body(self._world(robot, target, arc).rotated(-theta), dt)
        omega = self._turn(target.heading, theta, robot.angular_velocity)
        return BodyTwist(vx=body.x, vy=body.y, omega=omega)

    def _world(self, robot: TrackedObject, target: Target, arc: Arc) -> Vec2:
        if target.hold_position:
            world = ZERO
        elif target.follow_arc and self._near_arc(robot.position, arc):
            world = self._along_arc(robot.position, target.position, arc)
        else:
            world = (target.position - robot.position) * self._kp_pos
        if target.keep_clear_of is not None:
            world = self._keep_clear(robot.position, target.keep_clear_of, world)
        return world

    def _body(self, wanted: Vec2, dt: float) -> Vec2:
        body = self._limit_accel(self._limit_speed(wanted), dt)
        self._last_body = body
        return body

    def _near_arc(self, position: Vec2, arc: Arc) -> bool:
        return abs((position - arc.center).norm() - arc.radius) < FOLLOW_ARC_BAND

    def _along_arc(self, position: Vec2, goal: Vec2, arc: Arc) -> Vec2:
        phi_robot = self._arc.angle_of(arc, position)
        phi_goal = self._arc.angle_of(arc, goal)
        arc_error = (phi_goal - phi_robot) * arc.radius
        rel = position - arc.center
        radial_error = arc.radius - rel.norm()
        tangential = self._arc.tangent(arc, phi_robot) * (self._kp_pos * arc_error)
        return tangential + rel.unit() * (self._kp_pos * radial_error)

    def _keep_clear(self, position: Vec2, obstacle: Vec2, world: Vec2) -> Vec2:
        """Drop the part of the motion that heads into the ball when the ball is too close."""
        offset = obstacle - position
        if offset.norm() >= self._clearance:
            return world
        towards = world.dot(offset.unit())
        return world - offset.unit() * towards if towards > 0.0 else world

    def _limit_speed(self, body: Vec2) -> Vec2:
        scale = math.hypot(body.x / self._v_forward, body.y / self._v_lateral)
        return body * (1.0 / scale) if scale > 1.0 else body

    def _limit_accel(self, body: Vec2, dt: float) -> Vec2:
        step = body - self._last_body
        max_step = self._a_max * dt
        if step.norm() > max_step:
            step = step.unit() * max_step
        return self._last_body + step

    def _turn(self, heading: float, theta: float, angular_velocity: float) -> float:
        error = angle_error(heading, theta)
        if abs(error) > FLIP_GUARD and self._last_turn != 0.0 and error * self._last_turn < 0.0:
            error += math.copysign(math.tau, self._last_turn)
        if abs(error) <= self._deadband:
            self._last_turn = 0.0
            return 0.0
        omega = self._kp_heading * error - self._kd_heading * angular_velocity
        omega = clamp(omega, -self._omega_max, self._omega_max)
        self._last_turn = math.copysign(1.0, omega) if omega != 0.0 else 0.0
        return omega


class StrafeController(HolonomicController):
    """Lateral motion and rotation only: the body x component of every command is zero.

    A goal that cannot be reached by sliding while holding the target heading is reached in
    transit: the robot turns side-on to the motion, slides, and takes the target heading (towards
    the ball) back once the motion fits the side again or the goal is within `transit_exit`.
    The side minimises the turn into transit plus the turn back to the target heading; it changes
    only when the other side saves more than `SIDE_HYSTERESIS`, so the robot does not flip back
    and forth when the motion is near 90° off either side.

    The robot slides only while the motion lies within `strafe_cone` of its current side and fades
    out by twice the cone: sliding along a side that points elsewhere would carry it off the line
    to the goal, past the posts or out of the zone, while it is still turning.

    A goal off the side but nearer than `transit_enter` cannot be reached without the transit
    either; the robot enters it once the goal has stayed there `STALL_S`. Entering at once would
    turn the robot away from a rolling ball on every small step of its shadow point.
    """

    def __init__(
        self, *, strafe_cone: float, transit_enter: float, transit_exit: float, **kwargs: Any
    ) -> None:
        super().__init__(**kwargs)
        self._cone = strafe_cone
        self._enter = transit_enter
        self._exit = transit_exit
        self._transit = False
        self._side = 0.0
        self._stalled = 0.0

    def reset(self) -> None:
        super().reset()
        self._transit = False
        self._side = 0.0
        self._stalled = 0.0

    def command(self, robot: TrackedObject, target: Target, arc: Arc, dt: float) -> BodyTwist:
        theta = robot.pose.theta
        world = self._world(robot, target, arc)
        heading = self._heading(robot, target, world, dt)
        slide = world.rotated(-theta).y * self._fit(self._off_side(world, theta))
        body = self._body(v2(0.0, slide), dt)
        omega = self._turn(heading, theta, robot.angular_velocity)
        return BodyTwist(vx=0.0, vy=body.y, omega=omega)

    def _heading(self, robot: TrackedObject, target: Target, world: Vec2, dt: float) -> float:
        remaining = (target.position - robot.position).norm()
        off = self._off_side(world, target.heading)
        stuck = not self._transit and off > self._cone and remaining > self._exit
        self._stalled = self._stalled + dt if stuck else 0.0
        if self._transit:
            if remaining < self._exit or off < self._cone * CONE_EXIT_SHARE:
                self._transit = False
        elif off > self._cone and (remaining > self._enter or self._stalled >= STALL_S):
            self._transit = True
            self._side = 0.0
            self._stalled = 0.0
        if not self._transit:
            return target.heading
        self._side = self._choose_side(world.angle(), robot.pose.theta, target.heading)
        return self._side_on(world.angle(), self._side)

    @staticmethod
    def _off_side(world: Vec2, heading: float) -> float:
        """Angle between the motion and the body's lateral axis when holding `heading`."""
        if world.norm() == 0.0:
            return 0.0
        local = world.rotated(-heading)
        return math.atan2(abs(local.x), abs(local.y))

    def _fit(self, off: float) -> float:
        return clamp((2.0 * self._cone - off) / self._cone, 0.0, 1.0)

    @staticmethod
    def _side_on(direction: float, side: float) -> float:
        """Heading that puts body +y (side +1) or −y (side −1) along `direction`."""
        return wrap_angle(direction - side * math.pi / 2)

    def _choose_side(self, direction: float, theta: float, final: float) -> float:
        def cost(side: float) -> float:
            heading = self._side_on(direction, side)
            return abs(angle_error(heading, theta)) + abs(angle_error(final, heading))

        best = 1.0 if cost(1.0) <= cost(-1.0) else -1.0
        if self._side == 0.0 or cost(best) < cost(self._side) - SIDE_HYSTERESIS:
            return best
        return self._side


class TankController(StrafeController):
    """Forward/backward motion and rotation only: one bridge channel per side of the body.

    The transit of `StrafeController` about the body x axis instead of y: a goal that is not
    ahead or behind is reached nose- or tail-on, and the robot turns back to the target heading
    (towards the ball) at the goal. Following the arc therefore means driving along its tangent
    with the side, not the front, towards the ball until the robot stops.
    """

    def command(self, robot: TrackedObject, target: Target, arc: Arc, dt: float) -> BodyTwist:
        theta = robot.pose.theta
        world = self._world(robot, target, arc)
        heading = self._heading(robot, target, world, dt)
        drive = world.rotated(-theta).x * self._fit(self._off_side(world, theta))
        body = self._body(v2(drive, 0.0), dt)
        omega = self._turn(heading, theta, robot.angular_velocity)
        return BodyTwist(vx=body.x, vy=0.0, omega=omega)

    @staticmethod
    def _off_side(world: Vec2, heading: float) -> float:
        """Angle between the motion and the body's longitudinal axis when holding `heading`."""
        if world.norm() == 0.0:
            return 0.0
        local = world.rotated(-heading)
        return math.atan2(abs(local.y), abs(local.x))

    @staticmethod
    def _side_on(direction: float, side: float) -> float:
        """Heading that puts the nose (side +1) or the tail (side −1) along `direction`."""
        return wrap_angle(direction + (0.0 if side > 0 else math.pi))


@factory
def get_motion_controller() -> MotionController:
    c = get_config()
    if c.motion.drive == "tank":
        return TankController(
            strafe_cone=c.motion.strafe_cone,
            transit_enter=c.motion.transit_enter,
            transit_exit=c.motion.transit_exit,
            **_holonomic_params(),
        )
    if c.motion.drive == "strafe":
        return StrafeController(
            strafe_cone=c.motion.strafe_cone,
            transit_enter=c.motion.transit_enter,
            transit_exit=c.motion.transit_exit,
            **_holonomic_params(),
        )
    return HolonomicController(**_holonomic_params())


def _holonomic_params() -> dict[str, Any]:
    c = get_config()
    return dict(
        arc_model=get_arc_model(),
        v_max_forward=c.motion.v_max_forward,
        v_max_lateral=c.motion.v_max_lateral,
        a_max=c.motion.a_max,
        omega_max=c.motion.omega_max,
        kp_pos=c.motion.kp_pos,
        kp_heading=c.motion.kp_heading,
        kd_heading=c.motion.kd_heading,
        heading_deadband=c.modes.heading_deadband,
        clearance=c.robot.radius + c.modes.shadow.ball_clearance,
    )
