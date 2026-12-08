"""Body twist → four signed PWM values for an X-configured mecanum chassis (research R10).

Wheel speeds are normalised so that full forward speed is 1. The slew limit acts on these
normalised values, before the dead-zone mapping, so ramping up from rest never produces a PWM
inside the dead zone (data-model `WheelCommand`).
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

from defender.core.config import factory, get_config
from defender.entities.decision import BodyTwist, WheelCommand

WHEELS = ("fl", "fr", "rl", "rr")


class WheelMixer(ABC):
    @abstractmethod
    def mix(self, twist: BodyTwist) -> WheelCommand:
        """PWM for the twist, rate-limited against the previous command."""
        raise NotImplementedError()

    @abstractmethod
    def stop(self) -> WheelCommand:
        """Immediate zero command; the next `mix` ramps up from rest."""
        raise NotImplementedError()

    @abstractmethod
    def wire(self, signs: tuple[int, int, int, int], pwm: int) -> WheelCommand:
        """Raw PWM per wheel for chassis tests: only inversion is applied, no mixing or slew."""
        raise NotImplementedError()


@dataclass(kw_only=True, frozen=True, slots=True)
class WheelWiring:
    invert: bool
    trim: float


class MecanumMixer(WheelMixer):
    def __init__(
        self,
        *,
        half_wheelbase: float,
        half_track: float,
        v_ref: float,
        pwm_max: int,
        deadzone: int,
        epsilon: float,
        slew_per_tick: float,
        wiring: dict[str, WheelWiring],
    ) -> None:
        self._k = half_wheelbase + half_track
        self._v_ref = v_ref
        self._pwm_max = pwm_max
        self._deadzone = deadzone
        self._epsilon = epsilon
        self._slew = slew_per_tick
        self._wiring = [wiring[name] for name in WHEELS]
        self._last = [0.0, 0.0, 0.0, 0.0]

    def mix(self, twist: BodyTwist) -> WheelCommand:
        wanted = self._normalised(twist)
        ramped = [
            last + max(-self._slew, min(self._slew, want - last))
            for last, want in zip(self._last, wanted, strict=True)
        ]
        self._last = ramped
        values = [
            self._to_pwm(w * wiring.trim, wiring.invert)
            for w, wiring in zip(ramped, self._wiring, strict=True)
        ]
        return WheelCommand(fl=values[0], fr=values[1], rl=values[2], rr=values[3])

    def stop(self) -> WheelCommand:
        self._last = [0.0, 0.0, 0.0, 0.0]
        return WheelCommand.STOP

    def wire(self, signs: tuple[int, int, int, int], pwm: int) -> WheelCommand:
        pwm = max(0, min(self._pwm_max, pwm))
        values = [
            (-1 if wiring.invert else 1) * sign * pwm
            for sign, wiring in zip(signs, self._wiring, strict=True)
        ]
        return WheelCommand(fl=values[0], fr=values[1], rl=values[2], rr=values[3])

    def _normalised(self, twist: BodyTwist) -> list[float]:
        vx, vy, turn = twist.vx, twist.vy, self._k * twist.omega
        raw = [vx - vy - turn, vx + vy + turn, vx + vy - turn, vx - vy + turn]
        wheels = [w / self._v_ref for w in raw]
        peak = max(abs(w) for w in wheels)
        return [w / peak for w in wheels] if peak > 1.0 else wheels

    def _to_pwm(self, w: float, invert: bool) -> int:
        if abs(w) < self._epsilon:
            return 0
        magnitude = self._deadzone + abs(w) * (self._pwm_max - self._deadzone)
        value = int(min(self._pwm_max, math.ceil(magnitude)))
        signed = int(math.copysign(value, w))
        return -signed if invert else signed


@factory
def get_wheel_mixer() -> WheelMixer:
    c = get_config()
    w = c.wheels
    return MecanumMixer(
        half_wheelbase=c.robot.half_wheelbase,
        half_track=c.robot.half_track,
        v_ref=c.motion.v_max_forward,
        pwm_max=w.pwm_max,
        deadzone=w.deadzone,
        epsilon=w.epsilon,
        slew_per_tick=w.slew_per_tick,
        wiring={
            name: WheelWiring(invert=getattr(w, name).invert, trim=getattr(w, name).trim)
            for name in WHEELS
        },
    )
