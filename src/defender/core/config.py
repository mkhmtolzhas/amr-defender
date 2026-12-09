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
    # Share of the ball's speed into a wall that comes back out of it: a table-tennis ball on the
    # foam walls barely bounces (research R20).
    wall_restitution: float = Field(default=0.1, ge=0, le=1)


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


class KalmanConfig(_Section):
    """Noise of the constant-velocity Kalman filter (research R20)."""

    accel: float = Field(default=3.0, gt=0)  # m/s²: velocity change allowed between frames
    turn_accel: float = Field(default=20.0, gt=0)  # rad/s²
    position: float = Field(default=0.005, gt=0)  # m: noise of one vision frame
    heading: float = Field(default=0.05, gt=0)  # rad
    stamp_jitter_s: float = Field(default=0.03, ge=0)  # spread of arrival around capture + delay
    maneuver_speed: float = Field(default=1.0, gt=0)  # m/s: velocity change of a kick or bounce


class TrackingConfig(_Section):
    # `kalman` predicts and corrects; `regression` is the window slope + EMA (research R6, R20).
    filter: Literal["kalman", "regression"] = "regression"
    kalman: KalmanConfig = KalmanConfig()
    window_s: float = Field(gt=0)
    ema_alpha: float = Field(gt=0, le=1)
    max_plausible_speed: float = Field(gt=0)
    max_extrapolation_s: float = Field(ge=0)
    # Measured on the field (research R19): a frame shows the world this long before it arrives,
    # and a wheel command moves the body this long after it is sent. 0 = no compensation.
    vision_delay_s: float = Field(default=0.0, ge=0, le=1.0)
    actuation_delay_s: float = Field(default=0.0, ge=0, le=1.0)
    # With compensation: how far one robot frame pulls the pose predicted from the commands
    # (1 = trust the frame alone), and how long the robot drives on its commands alone after
    # `timeouts.robot_pose_s` without a frame (research R20).
    vision_weight: float = Field(default=1.0, gt=0, le=1.0)
    coast_s: float = Field(default=0.0, ge=0, le=1.0)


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
    drive: Literal["holonomic", "strafe", "tank"]
    strafe_cone: float = Field(gt=0, lt=math.pi / 2)
    transit_enter: float = Field(gt=0)
    transit_exit: float = Field(gt=0)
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
    # Measured on the field: body speed at `pwm_max` (m/s) and the effective lever of a turn,
    # wheel speed / ω (m). Unset → `motion.v_max_forward` and `robot.half_wheelbase + half_track`.
    v_full: float | None = Field(default=None, gt=0)
    turn_k: float | None = Field(default=None, gt=0)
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


class RosConfig(_Section):
    """Names on the shared ROS graph: two robots must not share a node, pose or telemetry topic."""

    node_name: str = "defender"
    robot_pose_topic: str = "/vision/defender/pose"
    telemetry_prefix: str = "/defender"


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
    ros: RosConfig = RosConfig()
    telemetry: TelemetryConfig
    log: LogConfig

    @model_validator(mode="after")
    def _consistent(self) -> "DefenderConfig":
        errors = [message for ok, message in self._checks() if not ok]
        if errors:
            raise ValueError("; ".join(errors))
        return self

    def _checks(self) -> list[tuple[bool, str]]:
        f, r, a, m, mo = self.field, self.robot, self.arc, self.modes, self.motion
        tick = 1.0 / self.loop.rate_hz
        lateral_room = f.width / 2 - f.wall_margin - r.radius
        strafe = mo.drive == "strafe"
        return [
            (mo.transit_exit < mo.transit_enter, "motion.transit_exit must be < transit_enter"),
            (
                not strafe or a.r_min == a.r_max,
                "motion.drive=strafe cannot move radially on the arc: set arc.r_min == arc.r_max",
            ),
            (
                not strafe or not m.clear.enabled,
                "motion.drive=strafe cannot push forward: set modes.clear.enabled: false",
            ),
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
