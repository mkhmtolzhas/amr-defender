"""Mini kinematic simulator for scenario tests (tasks T028).

The robot is a disc of `robot.radius` that follows the commanded body twist exactly. The ball
rolls at constant velocity, bounces off the side walls and the far end, scores when it crosses
our goal line inside the mouth, and bounces off the robot. Every contact records the angle of
the ball relative to the robot's front, which is what SC-001 is about.
"""

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field

from defender.core.config import get_config
from defender.entities.decision import Decision
from defender.entities.geometry import ZERO, Pose, Vec2, heading_vector, v2, wrap_angle
from defender.entities.world import ObjectKind
from defender.usecase.defend import DefendUseCase, get_defend_usecase

BALL_RADIUS = 0.021
RESTITUTION = 0.4


@dataclass
class Contact:
    t: float
    bearing: float
    ball_speed: float


@dataclass
class SimResult:
    decisions: list[Decision] = field(default_factory=list)
    contacts: list[Contact] = field(default_factory=list)
    goals: list[float] = field(default_factory=list)
    robot: list[Pose] = field(default_factory=list)
    ball: list[Vec2] = field(default_factory=list)

    def modes(self) -> list[str]:
        return [d.mode.value for d in self.decisions]


class Sim:
    def __init__(
        self,
        *,
        robot: Pose,
        ball: Vec2 | None,
        ball_velocity: Vec2 = ZERO,
        hitter: Pose | None = None,
        noise: float = 0.0,
        seed: int = 0,
        robot_visible: Callable[[float], bool] = lambda t: True,
        ball_visible: Callable[[float], bool] = lambda t: True,
    ) -> None:
        c = get_config()
        self.cfg = c
        self.dt = 1.0 / c.loop.rate_hz
        self.usecase: DefendUseCase = get_defend_usecase()
        self.robot = robot
        self.ball = ball
        self.ball_velocity = ball_velocity
        self.hitter = hitter
        self.t = 0.0
        self._noise = noise
        self._rng = random.Random(seed)
        self._robot_visible = robot_visible
        self._ball_visible = ball_visible
        self._in_contact = False
        self._scored = False
        self._robot_world_velocity = ZERO
        self.result = SimResult()

    def kick(self, velocity: Vec2) -> None:
        self.ball_velocity = velocity

    def run(self, duration: float, until: Callable[["Sim"], bool] | None = None) -> SimResult:
        steps = round(duration / self.dt)
        for _ in range(steps):
            self.step()
            if until is not None and until(self):
                break
        return self.result

    def step(self) -> Decision:
        self._observe()
        decision, _ = self.usecase.step(self.t)
        self._move_robot(decision)
        self._move_ball()
        self.result.decisions.append(decision)
        self.result.robot.append(self.robot)
        if self.ball is not None:
            self.result.ball.append(self.ball)
        self.t += self.dt
        return decision

    def _jitter(self) -> float:
        return self._rng.gauss(0.0, self._noise) if self._noise > 0.0 else 0.0

    def _observe(self) -> None:
        c = self.cfg.robot
        if self._robot_visible(self.t):
            measured = self.robot.theta - c.heading_offset
            blue = self.robot.position - heading_vector(self.robot.theta) * c.body_offset
            self.usecase.observe(
                ObjectKind.ROBOT,
                blue.x + self._jitter(),
                blue.y + self._jitter(),
                measured + self._jitter(),
                self.t,
            )
        if self.ball is not None and self._ball_visible(self.t):
            self.usecase.observe(
                ObjectKind.BALL,
                self.ball.x + self._jitter(),
                self.ball.y + self._jitter(),
                0.0,
                self.t,
            )
        if self.hitter is not None:
            h = self.hitter
            self.usecase.observe(ObjectKind.HITTER, h.position.x, h.position.y, h.theta, self.t)

    def _robot_velocity(self, decision: Decision) -> Vec2:
        return v2(decision.twist.vx, decision.twist.vy).rotated(self.robot.theta)

    def _move_robot(self, decision: Decision) -> None:
        velocity = self._robot_velocity(decision)
        self.robot = Pose(
            position=self.robot.position + velocity * self.dt,
            theta=self.robot.theta + decision.twist.omega * self.dt,
        )
        self._robot_world_velocity = velocity

    def _move_ball(self) -> None:
        if self.ball is None or self._scored:
            return
        f = self.cfg.field
        ball = self.ball + self.ball_velocity * self.dt
        v = self.ball_velocity
        half_w, half_l = f.width / 2 - BALL_RADIUS, f.length / 2 - BALL_RADIUS
        if abs(ball.y) > half_w:
            ball, v = v2(ball.x, math.copysign(half_w, ball.y)), v2(v.x, -v.y)
        own_line = f.own_goal_side * f.length / 2
        crossed_own = (ball.x - own_line) * f.own_goal_side > 0
        if crossed_own and abs(ball.y) <= f.goal_width / 2:
            self._scored = True
            self.result.goals.append(self.t)
            self.ball, self.ball_velocity = ball, ZERO
            return
        if abs(ball.x) > half_l:
            ball, v = v2(math.copysign(half_l, ball.x), ball.y), v2(-v.x, v.y)
        self.ball, self.ball_velocity = ball, v
        self._collide()

    def _collide(self) -> None:
        assert self.ball is not None
        reach = self.cfg.robot.radius + BALL_RADIUS
        rel = self.ball - self.robot.position
        if rel.norm() >= reach:
            if rel.norm() > reach + 0.01:
                self._in_contact = False
            return
        n = rel.unit()
        robot_v = self._robot_world_velocity
        if not self._in_contact:
            self.result.contacts.append(
                Contact(
                    t=self.t,
                    bearing=wrap_angle(n.angle() - self.robot.theta),
                    ball_speed=(self.ball_velocity - robot_v).norm(),
                )
            )
        self._in_contact = True
        v_rel = self.ball_velocity - robot_v
        vn = v_rel.dot(n)
        if vn < 0.0:
            self.ball_velocity = self.ball_velocity - n * ((1.0 + RESTITUTION) * vn)
        self.ball = self.robot.position + n * reach


def shadow_pose(ball: Vec2) -> Pose:
    """Robot standing on the outer arc in the ball's shadow, facing the ball."""
    c = get_config()
    gc = v2(c.field.own_goal_side * c.field.length / 2, 0.0)
    rel = ball - gc
    position = gc + rel.unit() * c.arc.r_max
    return Pose(position=position, theta=(ball - position).angle())


def goal_point(fraction: float) -> Vec2:
    """Point on our goal line; fraction -1..1 spans post to post."""
    c = get_config()
    return v2(c.field.own_goal_side * c.field.length / 2, fraction * c.field.goal_width / 2)


def field_point(depth: float, lateral: float) -> Vec2:
    """Point `depth` metres in front of our goal line."""
    c = get_config()
    x = c.field.own_goal_side * (c.field.length / 2 - depth)
    return v2(x, lateral)
