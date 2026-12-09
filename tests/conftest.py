"""Every test runs against `config/defender.yaml` unless it asks for overrides via `configure`.

The yaml describes the robot as built (one L298N, front/rear pairs, `motion.drive: strafe`);
tests of another chassis ask for the `holonomic` or `tank` fixture. What is calibrated on the field
(goal side, marker heading and offset, wheel scale and inversion, turn gains) is pinned to
`REFERENCE`, so the tests describe the same reference robot whatever the field run wrote into
the yaml.
"""

import copy
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

from defender.core.config import DefenderConfig, get_config, set_config_path

ROOT = Path(__file__).resolve().parents[1]
BASE: dict[str, Any] = yaml.safe_load((ROOT / "config" / "defender.yaml").read_text("utf-8"))
REFERENCE: dict[str, Any] = {
    "field": {"own_goal_side": -1},
    # The reference body is the first robot's: chassis profiles below assume r_min 0.14 > radius.
    "robot": {
        "heading_offset": 0.0,
        "body_offset": 0.05,
        "radius": 0.10,
        "half_wheelbase": 0.06,
        "half_track": 0.07,
    },
    # The mini simulator has no vision latency: the field run softens the turn for 0.2-0.45 s of it.
    "motion": {"kp_heading": 4.0, "omega_max": 4.0},
    "tracking": {"vision_delay_s": 0.0, "actuation_delay_s": 0.0},
    "wheels": {
        "deadzone": 90,
        "v_full": None,
        "turn_k": None,
        **{name: {"invert": False} for name in ("fl", "fr", "rl", "rr")},
    },
}


def merged(overrides: dict[str, Any]) -> dict[str, Any]:
    result = copy.deepcopy(BASE)

    def apply(target: dict[str, Any], patch: dict[str, Any]) -> None:
        for key, value in patch.items():
            if isinstance(value, dict) and isinstance(target.get(key), dict):
                apply(target[key], value)
            else:
                target[key] = value

    apply(result, REFERENCE)
    apply(result, overrides)
    return result


Configure = Callable[..., DefenderConfig]


@pytest.fixture
def configure(tmp_path: Path) -> Configure:
    def apply(overrides: dict[str, Any] | None = None) -> DefenderConfig:
        path = tmp_path / "defender.yaml"
        path.write_text(yaml.safe_dump(merged(overrides or {})), "utf-8")
        set_config_path(path)
        return get_config()

    return apply


@pytest.fixture(autouse=True)
def default_config(configure: Configure) -> DefenderConfig:
    return configure()


CHASSIS: dict[str, dict[str, Any]] = {
    "holonomic": {
        "motion": {"drive": "holonomic"},
        "arc": {"r_min": 0.14},
        "modes": {"clear": {"enabled": True}},
    },
    "strafe": {
        "motion": {"drive": "strafe"},
        "arc": {"r_min": 0.26, "r_max": 0.26},
        "modes": {"clear": {"enabled": False}},
    },
    "tank": {
        "motion": {"drive": "tank"},
        "arc": {"r_min": 0.14},
        "modes": {"clear": {"enabled": True}},
    },
}


@pytest.fixture
def holonomic(configure: Configure) -> DefenderConfig:
    return configure(CHASSIS["holonomic"])


@pytest.fixture
def strafe(configure: Configure) -> DefenderConfig:
    return configure(CHASSIS["strafe"])


@pytest.fixture
def tank(configure: Configure) -> DefenderConfig:
    return configure(CHASSIS["tank"])
