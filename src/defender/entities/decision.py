"""Modes, targets and the commands one control tick produces."""

from dataclasses import dataclass
from enum import StrEnum
from typing import ClassVar

from defender.entities.geometry import Vec2


class Mode(StrEnum):
    STOP = "STOP"
    HOME = "HOME"
    RETURN_INSIDE = "RETURN_INSIDE"
    INTERCEPT = "INTERCEPT"
    RECOVER = "RECOVER"
    BLOCK_HITTER = "BLOCK_HITTER"
    SHADOW = "SHADOW"
    CLEAR = "CLEAR"


class ClearPhase(StrEnum):
    APPROACH = "APPROACH"
    PUSH = "PUSH"
    RETREAT = "RETREAT"


@dataclass(kw_only=True, frozen=True, slots=True)
class Target:
    position: Vec2
    heading: float
    source: Mode
    follow_arc: bool = False
    hold_position: bool = False
    keep_clear_of: Vec2 | None = None


@dataclass(kw_only=True, frozen=True, slots=True)
class ModeState:
    mode: Mode
    entered_at: float
    reason: str
    clear_phase: ClearPhase | None = None
    clear_push_origin: Vec2 | None = None
    last_target: Target | None = None


@dataclass(kw_only=True, frozen=True, slots=True)
class BodyTwist:
    """Body frame: vx forward (towards the green disc), vy left, omega counter-clockwise."""

    vx: float
    vy: float
    omega: float


@dataclass(kw_only=True, frozen=True, slots=True)
class WheelCommand:
    """Signed PWM per wheel; every value is 0 or at least the dead zone in magnitude."""

    fl: int
    fr: int
    rl: int
    rr: int

    STOP: ClassVar["WheelCommand"]

    def is_stop(self) -> bool:
        return self.fl == self.fr == self.rl == self.rr == 0


WheelCommand.STOP = WheelCommand(fl=0, fr=0, rl=0, rr=0)
ZERO_TWIST = BodyTwist(vx=0.0, vy=0.0, omega=0.0)


@dataclass(kw_only=True, frozen=True, slots=True)
class Decision:
    """Result of one tick; `target` is None only in STOP."""

    t: float
    mode: Mode
    clear_phase: ClearPhase | None
    reason: str
    target: Target | None
    twist: BodyTwist
    wheels: WheelCommand
    transition: bool
