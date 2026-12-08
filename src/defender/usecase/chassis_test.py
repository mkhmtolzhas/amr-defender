"""Fixed wheel patterns for checking wiring and roller orientation (FR-029b)."""

from defender.core.config import factory
from defender.entities.decision import WheelCommand
from defender.services.mecanum import WheelMixer, get_wheel_mixer

PATTERNS: dict[str, tuple[int, int, int, int]] = {
    "forward": (1, 1, 1, 1),
    "left": (-1, 1, 1, -1),
    "rotate": (-1, 1, -1, 1),
    "wheel:fl": (1, 0, 0, 0),
    "wheel:fr": (0, 1, 0, 0),
    "wheel:rl": (0, 0, 1, 0),
    "wheel:rr": (0, 0, 0, 1),
}


class ChassisTestUseCase:
    """`left` must slide the robot sideways without turning; `rotate` turns it counter-clockwise."""

    def __init__(self, *, mixer: WheelMixer) -> None:
        self._mixer = mixer

    def command(self, pattern: str, pwm: int) -> WheelCommand:
        if pattern not in PATTERNS:
            raise ValueError(f"unknown pattern {pattern!r}; expected one of {sorted(PATTERNS)}")
        return self._mixer.wire(PATTERNS[pattern], pwm)

    def stop(self) -> WheelCommand:
        return self._mixer.stop()


@factory
def get_chassis_test_usecase() -> ChassisTestUseCase:
    return ChassisTestUseCase(mixer=get_wheel_mixer())
