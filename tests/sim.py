"""Mini kinematic simulator for scenario tests (tasks T028).

The robot is a disc of `robot.radius` that follows the commanded body twist exactly, except that
with `motion.drive: strafe` the body x component is dropped and with `tank` the y component, as
the paired wheels do on the robot.
The ball rolls at constant velocity, barely bounces off the side walls and the far end
(`field.wall_restitution`: a table-tennis ball on foam), scores when it
crosses our goal line inside the mouth, and bounces off the robot. Every contact records the angle
of the ball relative to the robot's front, which is what SC-001 is about.

With a `FieldLink` the world is as slow as on the field (2026-12-08): vision frames are captured
irregularly and reach the laptop late and sometimes in bunches, the wheel command reaches the
robot late, and the body takes the speed the wheels drive at (slew included) with a lag. A loaded
laptop (`stall_rate`) now and then misses ticks: no command goes out, the ESP32 watchdog stops the
wheels after 0.25 s, and the frames that queued up meanwhile are stamped when the laptop resumes.
"""

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field

from defender.core.config import get_config
from defender.entities.decision import Decision
from defender.entities.geometry import ZERO, Pose, Vec2, heading_vector, v2, wrap_angle
from defender.entities.world import ObjectKind, WorldSnapshot
from defender.services.mecanum import get_wheel_mixer
from defender.services.motion_history import WHEEL_WATCHDOG_S
from defender.usecase.defend import DefendUseCase, get_defend_usecase

BALL_RADIUS = 0.021
RESTITUTION = 0.4


@dataclass(frozen=True)
class FieldLink:
    """Vision and actuation timing measured on the field, 2026-12-08 (research R19).

    Frames: 9.5 per second, gaps 101 ms median, 181 ms at the 90th percentile, 415 ms at most,
    11 % arrive bunched. Command to the first motion seen by vision: 0.22-0.45 s, median 0.33 s,
    which the capture delay below reproduces with the other terms.
    """

    vision_delay: float = 0.15
    frame_median: float = 0.10
    frame_sigma: float = 0.46
    frame_max: float = 0.42
    network_jitter: float = 0.03
    command_delay: float = 0.02
    motor_tau: float = 0.08
    # Laptop stalls (the micro-ROS run of 2026-12-08 had 54 ticks late by 0.05-3 s; UDP had none).
    stall_rate: float = 0.0
    stall_median: float = 0.15
    stall_max: float = 1.0


@dataclass(frozen=True)
class _Frame:
    arrival: float
    robot: tuple[float, float, float] | None
    ball: tuple[float, float] | None
    hitter: tuple[float, float, float] | None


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
        link: FieldLink | None = None,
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
        self.link = link
        self._next_capture = 0.0
        self._last_arrival = -1.0
        self._frames: list[_Frame] = []
        self._commands: list[tuple[float, Vec2, float]] = []
        self._applied: tuple[Vec2, float] = (ZERO, 0.0)
        self._last_sent = 0.0
        self._stall_until = -1.0
        self._resumed_at = -1.0
        self._held: Decision | None = None
        self.snapshot: WorldSnapshot | None = None
        self._body: tuple[Vec2, float] = (ZERO, 0.0)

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
        decision = self._decide()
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

    def _decide(self) -> Decision:
        """One tick of the laptop; while it is stalled the last decision stays on the wheels."""
        if self.link is None:
            self._observe()
            decision, self.snapshot = self.usecase.step(self.t)
            return decision
        self._capture(self.link)
        if self._held is not None and self._stalled(self.link):
            return self._held
        self._deliver()
        self._held, self.snapshot = self.usecase.step(self.t)
        self._last_sent = self.t
        return self._held

    def _stalled(self, link: FieldLink) -> bool:
        if self.t < self._stall_until:
            return True
        if self._stall_until >= 0.0:
            self._resumed_at, self._stall_until = self.t, -1.0
        if link.stall_rate > 0.0 and self._rng.random() < link.stall_rate * self.dt:
            pause = link.stall_median * math.exp(self._rng.gauss(0.0, 0.8))
            self._stall_until = self.t + min(pause, link.stall_max)
            return True
        return False

    def _capture(self, link: FieldLink) -> None:
        """Frames taken until now, each to arrive after the capture delay plus network jitter."""
        while self._next_capture <= self.t:
            t = self._next_capture
            c = self.cfg.robot
            robot = ball = hitter = None
            if self._robot_visible(t):
                blue = self.robot.position - heading_vector(self.robot.theta) * c.body_offset
                robot = (
                    blue.x + self._jitter(),
                    blue.y + self._jitter(),
                    self.robot.theta - c.heading_offset + self._jitter(),
                )
            if self.ball is not None and self._ball_visible(t):
                ball = (self.ball.x + self._jitter(), self.ball.y + self._jitter())
            if self.hitter is not None:
                hitter = (self.hitter.position.x, self.hitter.position.y, self.hitter.theta)
            arrival = t + link.vision_delay + self._rng.expovariate(1.0 / link.network_jitter)
            arrival = max(arrival, self._last_arrival)
            self._last_arrival = arrival
            self._frames.append(_Frame(arrival=arrival, robot=robot, ball=ball, hitter=hitter))
            gap = link.frame_median * math.exp(self._rng.gauss(0.0, link.frame_sigma))
            self._next_capture = t + min(gap, link.frame_max)

    def _deliver(self) -> None:
        while self._frames and self._frames[0].arrival <= self.t:
            f = self._frames.pop(0)
            stamp = max(f.arrival, self._resumed_at)  # queued during a stall: stamped on resume
            if f.robot is not None:
                self.usecase.observe(ObjectKind.ROBOT, *f.robot, stamp)
            if f.ball is not None:
                self.usecase.observe(ObjectKind.BALL, f.ball[0], f.ball[1], 0.0, stamp)
            if f.hitter is not None:
                self.usecase.observe(ObjectKind.HITTER, *f.hitter, stamp)

    def _linked_motion(self, link: FieldLink, decision: Decision) -> tuple[Vec2, float]:
        """Body velocity after the command delay and the motor lag; wheels as the mixer set them."""
        if self._last_sent == self.t:
            twist = get_wheel_mixer().twist_of(decision.wheels)
            drive = self.cfg.motion.drive
            vx = 0.0 if drive == "strafe" else twist.vx
            vy = 0.0 if drive == "tank" else twist.vy
            self._commands.append((self.t + link.command_delay, v2(vx, vy), twist.omega))
        while self._commands and self._commands[0][0] <= self.t:
            _, linear, omega = self._commands.pop(0)
            self._applied = (linear, omega)
        if self.t - self._last_sent >= WHEEL_WATCHDOG_S + link.command_delay:
            self._applied = (ZERO, 0.0)
        target = self._applied
        k = 1.0 - math.exp(-self.dt / link.motor_tau)
        body, omega = self._body
        self._body = (body + (target[0] - body) * k, omega + (target[1] - omega) * k)
        return self._body[0].rotated(self.robot.theta), self._body[1]

    def _robot_velocity(self, decision: Decision) -> Vec2:
        drive = self.cfg.motion.drive
        vx = 0.0 if drive == "strafe" else decision.twist.vx
        vy = 0.0 if drive == "tank" else decision.twist.vy
        return v2(vx, vy).rotated(self.robot.theta)

    def _move_robot(self, decision: Decision) -> None:
        if self.link is None:
            velocity, omega = self._robot_velocity(decision), decision.twist.omega
        else:
            velocity, omega = self._linked_motion(self.link, decision)
        self.robot = Pose(
            position=self.robot.position + velocity * self.dt,
            theta=self.robot.theta + omega * self.dt,
        )
        self._robot_world_velocity = velocity

    def _move_ball(self) -> None:
        if self.ball is None or self._scored:
            return
        f = self.cfg.field
        ball = self.ball + self.ball_velocity * self.dt
        v = self.ball_velocity
        half_w, half_l = f.width / 2 - BALL_RADIUS, f.length / 2 - BALL_RADIUS
        e = f.wall_restitution
        if abs(ball.y) > half_w:
            ball, v = v2(ball.x, math.copysign(half_w, ball.y)), v2(v.x, -v.y * e)
        own_line = f.own_goal_side * f.length / 2
        crossed_own = (ball.x - own_line) * f.own_goal_side > 0
        if crossed_own and abs(ball.y) <= f.goal_width / 2:
            self._scored = True
            self.result.goals.append(self.t)
            self.ball, self.ball_velocity = ball, ZERO
            return
        if abs(ball.x) > half_l:
            ball, v = v2(math.copysign(half_l, ball.x), ball.y), v2(-v.x * e, v.y)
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
