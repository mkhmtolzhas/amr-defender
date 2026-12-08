"""Target pose → holonomic body twist (research R9, FR-014, FR-017).

Translation and rotation are independent on mecanum wheels. Near the arc, `follow_arc` steers
along the circle (tangential speed from the arc-length error plus a radial pull) so the robot
slides along the arc instead of cutting the chord through the goal area.
"""

import math
from abc import ABC, abstractmethod

from defender.core.config import factory, get_config
from defender.entities.decision import BodyTwist, Target
from defender.entities.field import Arc
from defender.entities.geometry import ZERO, Vec2
from defender.entities.world import TrackedObject
from defender.services.arc import ArcModel, get_arc_model
from defender.services.geometry import angle_error, clamp

FOLLOW_ARC_BAND = 0.05
FLIP_GUARD = 0.85 * math.pi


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
        if target.hold_position:
            world = ZERO
        elif target.follow_arc and self._near_arc(robot.position, arc):
            world = self._along_arc(robot.position, target.position, arc)
        else:
            world = (target.position - robot.position) * self._kp_pos
        if target.keep_clear_of is not None:
            world = self._keep_clear(robot.position, target.keep_clear_of, world)
        body = self._limit_speed(world.rotated(-theta))
        body = self._limit_accel(body, dt)
        self._last_body = body
        omega = self._turn(target.heading, theta, robot.angular_velocity)
        return BodyTwist(vx=body.x, vy=body.y, omega=omega)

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


@factory
def get_motion_controller() -> MotionController:
    c = get_config()
    return HolonomicController(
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
