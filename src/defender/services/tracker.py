"""Vision frames → filtered objects with own velocity estimates (research R6).

The `/vision/*/vel` topics are unusable (ball speeds of 23 m/s on a 1.5 m field), so velocity is a
least-squares slope over a short window of accepted poses, smoothed by an EMA. Jumps that would
need an impossible speed are rejected; three rejections in a row mean the object really moved
(a ball put down by hand) and the history restarts from the new place.
"""

import math
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field

from defender.core.config import factory, get_config
from defender.entities.geometry import ZERO, Pose, Vec2, heading_vector, v2, wrap_angle
from defender.entities.world import ObjectKind, TrackedObject, WorldSnapshot


class Tracker(ABC):
    @abstractmethod
    def update_pose(self, kind: ObjectKind, x: float, y: float, theta: float, stamp: float) -> None:
        """Feed one vision frame received at `stamp`; the robot frame is the raw blue disc."""
        raise NotImplementedError()

    @abstractmethod
    def snapshot(self, now: float) -> WorldSnapshot:
        """Fresh objects extrapolated to `now`; an object older than its timeout is None."""
        raise NotImplementedError()


_REJECTS_BEFORE_RESET = 3


@dataclass
class _Track:
    samples: deque[tuple[float, float, float, float]] = field(default_factory=deque)
    velocity: Vec2 = ZERO
    angular_velocity: float = 0.0
    raw_theta: float = 0.0
    rejects: int = 0


class RegressionTracker(Tracker):
    def __init__(
        self,
        *,
        half_length: float,
        half_width: float,
        invalid_margin: float,
        window_s: float,
        ema_alpha: float,
        max_plausible_speed: float,
        max_extrapolation_s: float,
        body_offset: float,
        heading_offset: float,
        timeouts: dict[ObjectKind, float],
    ) -> None:
        self._half_length = half_length
        self._half_width = half_width
        self._invalid_margin = invalid_margin
        self._window_s = window_s
        self._alpha = ema_alpha
        self._max_speed = max_plausible_speed
        self._max_extrapolation_s = max_extrapolation_s
        self._body_offset = body_offset
        self._heading_offset = heading_offset
        self._timeouts = timeouts
        self._tracks: dict[ObjectKind, _Track] = {kind: _Track() for kind in ObjectKind}

    def update_pose(self, kind: ObjectKind, x: float, y: float, theta: float, stamp: float) -> None:
        if not self._plausible_frame(x, y, theta):
            return
        position = v2(x, y)
        if kind is ObjectKind.ROBOT:
            theta = theta + self._heading_offset
            position = position + heading_vector(theta) * self._body_offset
        track = self._tracks[kind]
        if track.samples and not self._consistent(track, position, stamp):
            track.rejects += 1
            if track.rejects < _REJECTS_BEFORE_RESET:
                return
            self._tracks[kind] = track = _Track()
        track.rejects = 0
        unwrapped = theta
        if track.samples:
            last_unwrapped = track.samples[-1][3]
            unwrapped = last_unwrapped + wrap_angle(theta - track.raw_theta)
        track.raw_theta = theta
        track.samples.append((stamp, position.x, position.y, unwrapped))
        while track.samples and stamp - track.samples[0][0] > self._window_s:
            track.samples.popleft()
        self._estimate_velocity(track)

    def snapshot(self, now: float) -> WorldSnapshot:
        return WorldSnapshot(
            now=now,
            ball=self._object(ObjectKind.BALL, now),
            robot=self._object(ObjectKind.ROBOT, now),
            hitter=self._object(ObjectKind.HITTER, now),
        )

    def _plausible_frame(self, x: float, y: float, theta: float) -> bool:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(theta)):
            return False
        return (
            abs(x) <= self._half_length + self._invalid_margin
            and abs(y) <= self._half_width + self._invalid_margin
        )

    def _consistent(self, track: _Track, position: Vec2, stamp: float) -> bool:
        last_t, last_x, last_y, _ = track.samples[-1]
        dt = stamp - last_t
        if dt <= 0.0:
            return False
        return (position - v2(last_x, last_y)).norm() / dt <= self._max_speed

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

    def _object(self, kind: ObjectKind, now: float) -> TrackedObject | None:
        track = self._tracks[kind]
        if not track.samples:
            return None
        stamp, x, y, theta = track.samples[-1]
        age = now - stamp
        if age > self._timeouts[kind]:
            return None
        lead = max(0.0, min(age, self._max_extrapolation_s))
        position = v2(x, y) + track.velocity * lead
        return TrackedObject(
            pose=Pose(position=position, theta=theta + track.angular_velocity * lead),
            velocity=track.velocity,
            angular_velocity=track.angular_velocity,
            stamp=stamp,
        )


@factory
def get_tracker() -> Tracker:
    c = get_config()
    return RegressionTracker(
        half_length=c.field.length / 2,
        half_width=c.field.width / 2,
        invalid_margin=c.field.invalid_margin,
        window_s=c.tracking.window_s,
        ema_alpha=c.tracking.ema_alpha,
        max_plausible_speed=c.tracking.max_plausible_speed,
        max_extrapolation_s=c.tracking.max_extrapolation_s,
        body_offset=c.robot.body_offset,
        heading_offset=c.robot.heading_offset,
        timeouts={
            ObjectKind.BALL: c.timeouts.ball_s,
            ObjectKind.ROBOT: c.timeouts.robot_pose_s,
            ObjectKind.HITTER: c.timeouts.hitter_s,
        },
    )
