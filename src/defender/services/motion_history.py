"""What the wheels were told to do, to carry a late vision pose of the robot forward to now.

Vision shows the robot as it was `tracking.vision_delay_s` ago (research R19). The laptop knows
every command it sent since, so the robot's pose now is the seen pose plus the motion those
commands drive: the twist each wheel command drives (`WheelMixer.twist_of`, slew included),
taking effect `tracking.actuation_delay_s` after it was sent and held until the next one, or
until the ESP32 watchdog stops the wheels when no next one comes (a stalled laptop, R20).
"""

import itertools
import math
from collections import deque

from defender.core.config import factory, get_config
from defender.entities.decision import ZERO_TWIST, BodyTwist
from defender.entities.geometry import Pose, Vec2, v2

# The ESP32 stops the wheels when no command came for this long (firmware/include/config.h).
WHEEL_WATCHDOG_S = 0.25


class MotionHistory:
    def __init__(
        self, *, actuation_delay: float, horizon: float, watchdog: float = WHEEL_WATCHDOG_S
    ) -> None:
        self._delay = actuation_delay
        self._watchdog = watchdog
        self._horizon = horizon
        self._log: deque[tuple[float, BodyTwist]] = deque()

    def record(self, sent_at: float, twist: BodyTwist) -> None:
        """The wheels were commanded to drive `twist` at `sent_at`; times only grow."""
        self._log.append((sent_at + self._delay, twist))
        while len(self._log) > 1 and sent_at - self._log[1][0] > self._horizon:
            self._log.popleft()

    def reset(self) -> None:
        self._log.clear()

    def twist_at(self, t: float) -> BodyTwist:
        """The twist the body drives at `t`: the last command in effect by then, unless stale."""
        current, since = ZERO_TWIST, t
        for effective, twist in self._log:
            if effective > t:
                break
            current, since = twist, effective
        return current if t - since < self._watchdog else ZERO_TWIST

    def advance(self, pose: Pose, start: float, end: float) -> Pose:
        """`pose` at `start` carried to `end` by the twists in effect in between."""
        if end <= start:
            return pose
        changes = (c for t, _ in self._log for c in (t, t + self._watchdog))
        cuts = [start, *sorted(c for c in changes if start < c < end), end]
        position, theta = pose.position, pose.theta
        for a, b in itertools.pairwise(cuts):
            twist, h = self.twist_at(a), b - a
            position = position + _arc_step(twist, h).rotated(theta)
            theta += twist.omega * h
        return Pose(position=position, theta=theta)


def _arc_step(twist: BodyTwist, h: float) -> Vec2:
    """Body-frame displacement after `h` of a constant twist: exact on the arc it drives."""
    turn = twist.omega * h
    if abs(turn) < 1e-9:
        return v2(twist.vx, twist.vy) * h
    s, c = math.sin(turn) / twist.omega, (1.0 - math.cos(turn)) / twist.omega
    return v2(s * twist.vx - c * twist.vy, c * twist.vx + s * twist.vy)


@factory
def get_motion_history() -> MotionHistory:
    c = get_config().tracking
    return MotionHistory(
        actuation_delay=c.actuation_delay_s,
        horizon=c.vision_delay_s + c.max_extrapolation_s + 1.0,
    )
