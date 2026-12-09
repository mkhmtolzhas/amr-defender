"""Vision frames → filtered objects with own velocity estimates (research R6, R19, R20).

The `/vision/*/vel` topics are unusable (ball speeds of 23 m/s on a 1.5 m field), so velocity is
estimated here from poses. Two filters share everything else (`tracking.filter`):

- `kalman`: a constant-velocity Kalman filter per axis — *predict* the object to the frame's
  capture time, then *correct* by the frame, weighted by how far it can be trusted. A frame is
  stamped at arrival and arrival jitters (frames come in bunches), so the stamp error times the
  object's speed counts as measurement noise: a bunched frame of a fast ball moves it less.
- `regression`: least-squares slope over a short window of poses, smoothed by an EMA.

A frame shows the world `vision_delay` before it arrives, so the filters work in capture time and
every object is carried to `now`: the ball and the hitter by their velocity (the ball bouncing off
the walls), the robot by the commands the laptop sent since (`MotionHistory`); a robot frame then
only pulls that prediction toward itself by `vision_weight`. Timeouts count from arrival; the
robot coasts on its own commands for `coast_s` more.

Jumps that would need an impossible speed are rejected; two rejected frames that agree with each
other mean the object really moved (a ball put down by hand) and the track restarts there.
"""

import math
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field
from typing import Any

from defender.core.config import factory, get_config
from defender.entities.geometry import ZERO, Pose, Vec2, heading_vector, v2, wrap_angle
from defender.entities.world import ObjectKind, TrackedObject, WorldSnapshot
from defender.services.motion_history import MotionHistory, get_motion_history


class Tracker(ABC):
    @abstractmethod
    def update_pose(self, kind: ObjectKind, x: float, y: float, theta: float, stamp: float) -> None:
        """Feed one vision frame received at `stamp`; the robot frame is the raw blue disc."""
        raise NotImplementedError()

    @abstractmethod
    def snapshot(self, now: float) -> WorldSnapshot:
        """Fresh objects extrapolated to `now`; an object older than its timeout is None."""
        raise NotImplementedError()


@dataclass(frozen=True)
class KalmanNoise:
    accel: float  # m/s²: how hard an object may change its velocity between frames
    turn_accel: float  # rad/s², the same for heading
    position: float  # m: vision noise of one frame
    heading: float  # rad
    stamp_jitter: float  # s: spread of arrival around capture + vision delay
    maneuver_speed: float  # m/s: velocity change a kick or a bounce may bring


# A frame further than this from the prediction (χ², 2 degrees of freedom: 13.8 is 0.1 %) means
# the object changed velocity between frames rather than vision noise.
MANEUVER_GATE = 13.8


@dataclass(frozen=True)
class FieldBounds:
    half_length: float
    half_width: float
    goal_half_width: float
    invalid_margin: float
    restitution: float


@dataclass(frozen=True)
class _State:
    """An object's filtered state at capture time `t`."""

    t: float
    position: Vec2
    velocity: Vec2
    theta: float
    omega: float


class _Axis:
    """Constant-velocity Kalman filter on one coordinate: value, rate and their covariance."""

    def __init__(self, value: float) -> None:
        self.p, self.v = value, 0.0
        self.a, self.b, self.d = 1e-4, 0.0, 1.0

    def predict(self, dt: float, accel: float) -> None:
        q = accel * accel
        self.p += self.v * dt
        self.a += 2 * self.b * dt + self.d * dt * dt + q * dt**4 / 4
        self.b += self.d * dt + q * dt**3 / 2
        self.d += q * dt * dt

    def surprise(self, measured: float, noise: float) -> float:
        """Squared innovation in units of its predicted variance."""
        innovation = measured - self.p
        return innovation * innovation / (self.a + noise * noise)

    def maneuver(self, velocity_std: float) -> None:
        """The object changed velocity (a kick, a bounce): forget how sure the velocity was."""
        self.d += velocity_std * velocity_std

    def correct(self, measured: float, noise: float) -> None:
        s = self.a + noise * noise
        k0, k1 = self.a / s, self.b / s
        innovation = measured - self.p
        self.p += k0 * innovation
        self.v += k1 * innovation
        a, b = self.a, self.b
        self.a, self.b, self.d = (1 - k0) * a, (1 - k0) * b, self.d - k1 * b


@dataclass
class _Track:
    last: tuple[float, Vec2] | None = None  # capture time and position of the last accepted frame
    pending: tuple[float, Vec2, float] | None = None  # a rejected frame awaiting a second opinion
    raw_theta: float = 0.0
    unwrapped: float = 0.0
    state: _State | None = None
    samples: deque[tuple[float, float, float, float]] = field(default_factory=deque)
    velocity: Vec2 = ZERO
    angular_velocity: float = 0.0
    axes: tuple[_Axis, _Axis, _Axis] | None = None
    pose: Pose | None = None  # robot under compensation: the estimate at `state.t`


class BaseTracker(Tracker):
    def __init__(
        self,
        *,
        bounds: FieldBounds,
        max_plausible_speed: float,
        max_extrapolation_s: float,
        body_offset: float,
        heading_offset: float,
        timeouts: dict[ObjectKind, float],
        vision_delay: float = 0.0,
        history: MotionHistory | None = None,
        vision_weight: float = 1.0,
        coast_s: float = 0.0,
    ) -> None:
        self._bounds = bounds
        self._max_speed = max_plausible_speed
        self._max_extrapolation_s = max_extrapolation_s
        self._body_offset = body_offset
        self._heading_offset = heading_offset
        self._timeouts = timeouts
        self._delay = vision_delay
        self._history = history if vision_delay > 0.0 else None
        self._weight = vision_weight
        self._coast = coast_s if self._history is not None else 0.0
        self._tracks: dict[ObjectKind, _Track] = {kind: _Track() for kind in ObjectKind}

    def update_pose(self, kind: ObjectKind, x: float, y: float, theta: float, stamp: float) -> None:
        if not self._plausible_frame(x, y, theta):
            return
        captured = stamp - self._delay
        position = v2(x, y)
        if kind is ObjectKind.ROBOT:
            theta = theta + self._heading_offset
            position = position + heading_vector(theta) * self._body_offset
        track = self._tracks[kind]
        if track.last is not None and not self._consistent(track.last, position, captured):
            pending = track.pending
            if pending is None or not self._consistent(pending[:2], position, captured):
                track.pending = (captured, position, theta)
                return
            track = self._tracks[kind] = _Track()
            self._accept(kind, track, *pending)
        self._accept(kind, track, captured, position, theta)

    def snapshot(self, now: float) -> WorldSnapshot:
        return WorldSnapshot(
            now=now,
            ball=self._object(ObjectKind.BALL, now),
            robot=self._object(ObjectKind.ROBOT, now),
            hitter=self._object(ObjectKind.HITTER, now),
        )

    def _accept(
        self, kind: ObjectKind, track: _Track, captured: float, position: Vec2, theta: float
    ) -> None:
        track.pending = None
        if track.last is None:
            track.unwrapped = theta
        else:
            track.unwrapped += wrap_angle(theta - track.raw_theta)
        track.raw_theta = theta
        track.last = (captured, position)
        if kind is ObjectKind.ROBOT and self._history is not None:
            self._blend_robot(track, captured, position, track.unwrapped)
        else:
            self._filter(track, captured, position, track.unwrapped)

    def _blend_robot(self, track: _Track, captured: float, position: Vec2, theta: float) -> None:
        """Predict the robot by the commands sent, then pull it toward the frame."""
        assert self._history is not None
        if track.pose is None or track.state is None:
            pose = Pose(position=position, theta=theta)
        else:
            prior = self._history.advance(track.pose, track.state.t, captured)
            w = self._weight
            pose = Pose(
                position=prior.position + (position - prior.position) * w,
                theta=prior.theta + wrap_angle(theta - prior.theta) * w,
            )
        track.pose = pose
        track.state = _State(
            t=captured, position=pose.position, velocity=ZERO, theta=pose.theta, omega=0.0
        )

    @abstractmethod
    def _filter(self, track: _Track, captured: float, position: Vec2, theta: float) -> None:
        """Fold one accepted frame into `track.state`."""
        raise NotImplementedError()

    def _plausible_frame(self, x: float, y: float, theta: float) -> bool:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(theta)):
            return False
        b = self._bounds
        return (
            abs(x) <= b.half_length + b.invalid_margin and abs(y) <= b.half_width + b.invalid_margin
        )

    def _consistent(self, last: tuple[float, Vec2], position: Vec2, captured: float) -> bool:
        last_t, last_position = last
        dt = captured - last_t
        if dt <= 0.0:
            return False
        return (position - last_position).norm() / dt <= self._max_speed

    def _object(self, kind: ObjectKind, now: float) -> TrackedObject | None:
        track = self._tracks[kind]
        state = track.state
        if state is None or track.last is None:
            return None
        arrived = track.last[0] + self._delay
        robot = kind is ObjectKind.ROBOT
        if now - arrived > self._timeouts[kind] + (self._coast if robot else 0.0):
            return None
        if robot and self._history is not None and track.pose is not None:
            pose = self._history.advance(track.pose, state.t, max(state.t, now))
            twist = self._history.twist_at(now)
            return TrackedObject(
                pose=pose,
                velocity=v2(twist.vx, twist.vy).rotated(pose.theta),
                angular_velocity=twist.omega,
                stamp=arrived,
            )
        lead = max(0.0, min(now - state.t, self._max_extrapolation_s + self._delay))
        position, velocity = state.position + state.velocity * lead, state.velocity
        if kind is ObjectKind.BALL:
            position, velocity = self._bounce(position, velocity)
        else:
            position = self._clamp(position)
        return TrackedObject(
            pose=Pose(position=position, theta=state.theta + state.omega * lead),
            velocity=velocity,
            angular_velocity=state.omega,
            stamp=arrived,
        )

    def _bounce(self, position: Vec2, velocity: Vec2) -> tuple[Vec2, Vec2]:
        """A ball predicted into a wall stops there, coming back by `restitution`; not in a goal."""
        b = self._bounds
        e = b.restitution
        x, y, vx, vy = position.x, position.y, velocity.x, velocity.y
        if abs(y) > b.half_width:
            y, vy = math.copysign(b.half_width - (abs(y) - b.half_width) * e, y), -vy * e
        if abs(x) > b.half_length and abs(y) > b.goal_half_width:
            x, vx = math.copysign(b.half_length - (abs(x) - b.half_length) * e, x), -vx * e
        return v2(x, y), v2(vx, vy)

    def _clamp(self, position: Vec2) -> Vec2:
        b = self._bounds
        return v2(
            max(-b.half_length, min(b.half_length, position.x)),
            max(-b.half_width, min(b.half_width, position.y)),
        )


class KalmanTracker(BaseTracker):
    def __init__(self, *, noise: KalmanNoise, **common: Any) -> None:
        super().__init__(**common)
        self._noise = noise

    def _filter(self, track: _Track, captured: float, position: Vec2, theta: float) -> None:
        n = self._noise
        if track.axes is None or track.state is None:
            track.axes = (_Axis(position.x), _Axis(position.y), _Axis(theta))
        else:
            dt = captured - track.state.t
            ax, ay, at = track.axes
            ax.predict(dt, n.accel)
            ay.predict(dt, n.accel)
            at.predict(dt, n.turn_accel)
            rx = math.hypot(n.position, ax.v * n.stamp_jitter)
            ry = math.hypot(n.position, ay.v * n.stamp_jitter)
            rt = math.hypot(n.heading, at.v * n.stamp_jitter)
            if ax.surprise(position.x, rx) + ay.surprise(position.y, ry) > MANEUVER_GATE:
                ax.maneuver(n.maneuver_speed)
                ay.maneuver(n.maneuver_speed)
            if at.surprise(theta, rt) > MANEUVER_GATE / 2:
                at.maneuver(n.maneuver_speed / n.position * n.heading)
            ax.correct(position.x, rx)
            ay.correct(position.y, ry)
            at.correct(theta, rt)
        ax, ay, at = track.axes
        track.state = _State(
            t=captured, position=v2(ax.p, ay.p), velocity=v2(ax.v, ay.v), theta=at.p, omega=at.v
        )


class RegressionTracker(BaseTracker):
    def __init__(self, *, window_s: float, ema_alpha: float, **common: Any) -> None:
        super().__init__(**common)
        self._window_s = window_s
        self._alpha = ema_alpha

    def _filter(self, track: _Track, captured: float, position: Vec2, theta: float) -> None:
        track.samples.append((captured, position.x, position.y, theta))
        while track.samples and captured - track.samples[0][0] > self._window_s:
            track.samples.popleft()
        self._estimate_velocity(track)
        track.state = _State(
            t=captured,
            position=position,
            velocity=track.velocity,
            theta=theta,
            omega=track.angular_velocity,
        )

    def _estimate_velocity(self, track: _Track) -> None:
        if len(track.samples) < 2:
            return
        ts = [s[0] for s in track.samples]
        t_mean = sum(ts) / len(ts)
        var = sum((t - t_mean) ** 2 for t in ts)
        if var <= 0.0:
            return

        def slope(index: int) -> float:
            values = [s[index] for s in track.samples]
            v_mean = sum(values) / len(values)
            return sum((t - t_mean) * (v - v_mean) for t, v in zip(ts, values, strict=True)) / var

        a = self._alpha
        raw = v2(slope(1), slope(2))
        track.velocity = raw * a + track.velocity * (1.0 - a)
        track.angular_velocity = a * slope(3) + (1.0 - a) * track.angular_velocity


@factory
def get_tracker() -> Tracker:
    c = get_config()
    t = c.tracking
    common: dict[str, Any] = {
        "bounds": FieldBounds(
            half_length=c.field.length / 2,
            half_width=c.field.width / 2,
            goal_half_width=c.field.goal_width / 2,
            invalid_margin=c.field.invalid_margin,
            restitution=c.field.wall_restitution,
        ),
        "max_plausible_speed": t.max_plausible_speed,
        "max_extrapolation_s": t.max_extrapolation_s,
        "body_offset": c.robot.body_offset,
        "heading_offset": c.robot.heading_offset,
        "timeouts": {
            ObjectKind.BALL: c.timeouts.ball_s,
            ObjectKind.ROBOT: c.timeouts.robot_pose_s,
            ObjectKind.HITTER: c.timeouts.hitter_s,
        },
        "vision_delay": t.vision_delay_s,
        "history": get_motion_history(),
        "vision_weight": t.vision_weight,
        "coast_s": t.coast_s,
    }
    if t.filter == "regression":
        return RegressionTracker(window_s=t.window_s, ema_alpha=t.ema_alpha, **common)
    k = t.kalman
    return KalmanTracker(
        noise=KalmanNoise(
            accel=k.accel,
            turn_accel=k.turn_accel,
            position=k.position,
            heading=k.heading,
            stamp_jitter=k.stamp_jitter_s,
            maneuver_speed=k.maneuver_speed,
        ),
        **common,
    )
