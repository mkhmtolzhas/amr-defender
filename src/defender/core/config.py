"""YAML parameters (contracts/config.md), validated at load, plus the factory registry.

`get_config()` is read only by `main.py` and by `get_*` factories (constitution II). Every factory
is declared with `@factory`, so `set_config_path()` can drop all cached instances at once — tests
and repeated replays then get fresh, stateless-at-start objects.
"""

import math
from collections.abc import Callable
from functools import lru_cache
from pathlib import Path
from typing import Literal, cast

import yaml
from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator


class ConfigError(Exception):
    """Configuration is missing or invalid; the process must not start."""


class _Section(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class FieldConfig(_Section):
    length: float = Field(gt=0)
    width: float = Field(gt=0)
    own_goal_side: Literal[-1, 1]
    goal_width: float = Field(gt=0)
    wall_margin: float = Field(ge=0)
    post_margin: float = Field(ge=0)
    defense_zone_depth: float = Field(gt=0)
    invalid_margin: float = Field(ge=0)


class RobotConfig(_Section):
    body_offset: float
    heading_offset: float
    radius: float = Field(gt=0)
    half_wheelbase: float = Field(gt=0)
    half_track: float = Field(gt=0)


class ArcConfig(_Section):
    r_min: float = Field(gt=0)
    r_max: float = Field(gt=0)
    d_near: float = Field(ge=0)
    d_far: float = Field(gt=0)
    radius_smoothing: float = Field(gt=0, le=1)


class TrackingConfig(_Section):
    window_s: float = Field(gt=0)
    ema_alpha: float = Field(gt=0, le=1)
    max_plausible_speed: float = Field(gt=0)
    max_extrapolation_s: float = Field(ge=0)


class TimeoutsConfig(_Section):
    robot_pose_s: float = Field(gt=0)
    ball_s: float = Field(gt=0)
    hitter_s: float = Field(gt=0)
    stop_release_s: float = Field(ge=0)
    ball_reacquire_s: float = Field(ge=0)


class ShadowConfig(_Section):
    ball_clearance: float = Field(ge=0)


class InterceptConfig(_Section):
    v_enter: float = Field(gt=0)
    v_exit: float = Field(gt=0)
    post_margin_exit: float = Field(ge=0)
    horizon_s: float = Field(gt=0)


class RecoverConfig(_Section):
    off_arc_enter: float = Field(gt=0)
    off_arc_exit: float = Field(gt=0)


class HitterConfig(_Section):
    possession_enter: float = Field(gt=0)
    possession_exit: float = Field(gt=0)


class ClearConfig(_Section):
    enabled: bool
    v_max: float = Field(gt=0)
    hitter_min: float = Field(gt=0)
    hitter_abort: float = Field(gt=0)
    allow_without_hitter: bool
    arm_s: float = Field(ge=0)
    timeout_s: float = Field(gt=0)
    push_distance: float = Field(gt=0)


class ModesConfig(_Section):
    min_dwell_s: float = Field(ge=0)
    heading_deadband: float = Field(ge=0)
    shadow: ShadowConfig
    intercept: InterceptConfig
    recover: RecoverConfig
    inside_hysteresis: float = Field(ge=0)
    hitter: HitterConfig
    clear: ClearConfig


class MotionConfig(_Section):
    v_max_forward: float = Field(gt=0)
    v_max_lateral: float = Field(gt=0)
    a_max: float = Field(gt=0)
    omega_max: float = Field(gt=0)
    kp_pos: float = Field(gt=0)
    kp_heading: float = Field(gt=0)
    kd_heading: float = Field(ge=0)


class WheelTrim(_Section):
    invert: bool
    trim: float = Field(gt=0, le=1)


class WheelsConfig(_Section):
    pwm_max: int = Field(gt=0)
    deadzone: int = Field(ge=0)
    epsilon: float = Field(ge=0, lt=1)
    slew_per_tick: float = Field(gt=0, le=1)
    fl: WheelTrim
    fr: WheelTrim
    rl: WheelTrim
    rr: WheelTrim


class LoopConfig(_Section):
    rate_hz: float = Field(ge=30)


class UdpConfig(_Section):
    host: str
    port: int = Field(gt=0, lt=65536)


class OutputConfig(_Section):
    transport: Literal["ros", "udp"]
    topic_prefix: str
    stop_repeats: int = Field(ge=1)
    udp: UdpConfig


class TelemetryConfig(_Section):
    publish_state: bool
    publish_target: bool


class LogConfig(_Section):
    level: Literal["DEBUG", "INFO", "WARNING", "ERROR"]
    status_hz: float = Field(gt=0)


class DefenderConfig(_Section):
    field: FieldConfig
    robot: RobotConfig
    arc: ArcConfig
    tracking: TrackingConfig
    timeouts: TimeoutsConfig
    modes: ModesConfig
    motion: MotionConfig
    wheels: WheelsConfig
    loop: LoopConfig
    output: OutputConfig
    telemetry: TelemetryConfig
    log: LogConfig

    @model_validator(mode="after")
    def _consistent(self) -> "DefenderConfig":
        errors = [message for ok, message in self._checks() if not ok]
        if errors:
            raise ValueError("; ".join(errors))
        return self

    def _checks(self) -> list[tuple[bool, str]]:
        f, r, a, m = self.field, self.robot, self.arc, self.modes
        tick = 1.0 / self.loop.rate_hz
        lateral_room = f.width / 2 - f.wall_margin - r.radius
        return [
            (a.r_min <= a.r_max, "arc.r_min must be <= arc.r_max"),
            (a.r_min > r.radius, "arc.r_min must exceed robot.radius"),
            (a.d_near < a.d_far, "arc.d_near must be < arc.d_far"),
            (a.r_max + r.radius < f.length / 2, "arc.r_max + robot.radius must stay in our half"),
            (a.r_max < f.defense_zone_depth, "arc.r_max must be < field.defense_zone_depth"),
            (f.goal_width < f.width, "field.goal_width must be < field.width"),
            (
                f.goal_width / 2 + f.post_margin < lateral_room,
                "goal_width/2 + post_margin must leave room to the walls",
            ),
            (m.intercept.v_exit < m.intercept.v_enter, "intercept.v_exit must be < v_enter"),
            (
                m.recover.off_arc_exit < m.recover.off_arc_enter,
                "recover.off_arc_exit must be < off_arc_enter",
            ),
            (
                m.hitter.possession_enter < m.hitter.possession_exit,
                "hitter.possession_enter must be < possession_exit",
            ),
            (m.clear.hitter_abort < m.clear.hitter_min, "clear.hitter_abort must be < hitter_min"),
            (self.wheels.deadzone < self.wheels.pwm_max, "wheels.deadzone must be < pwm_max"),
            (
                min(
                    self.timeouts.robot_pose_s,
                    self.timeouts.ball_s,
                    self.timeouts.hitter_s,
                )
                > tick,
                "every timeout must exceed one control tick",
            ),
            (math.isfinite(r.heading_offset), "robot.heading_offset must be finite"),
        ]


def load_config(path: str | Path) -> DefenderConfig:
    try:
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigError(f"cannot read {path}: {exc}") from exc
    try:
        return DefenderConfig.model_validate(raw)
    except ValidationError as exc:
        raise ConfigError(f"invalid {path}:\n{exc}") from exc


_config_path: Path | None = None
_registry: list[Callable[[], None]] = []


def factory[F: Callable](fn: F) -> F:
    """`lru_cache(maxsize=1)` that `set_config_path` can reset together with every other factory."""
    cached = lru_cache(maxsize=1)(fn)
    _registry.append(cached.cache_clear)
    return cast(F, cached)


def reset_factories() -> None:
    """Drop every cached object, so the next `get_*` call builds a fresh, stateless graph."""
    for clear in _registry:
        clear()


def set_config_path(path: str | Path) -> None:
    global _config_path
    _config_path = Path(path)
    reset_factories()


@factory
def get_config() -> DefenderConfig:
    if _config_path is None:
        raise ConfigError("config path is not set; main.py must call set_config_path first")
    return load_config(_config_path)
