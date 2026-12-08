"""Every test runs against `config/defender.yaml` unless it asks for overrides via `configure`."""

import copy
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

from defender.core.config import DefenderConfig, get_config, set_config_path

ROOT = Path(__file__).resolve().parents[1]
BASE: dict[str, Any] = yaml.safe_load((ROOT / "config" / "defender.yaml").read_text("utf-8"))


def merged(overrides: dict[str, Any]) -> dict[str, Any]:
    result = copy.deepcopy(BASE)

    def apply(target: dict[str, Any], patch: dict[str, Any]) -> None:
        for key, value in patch.items():
            if isinstance(value, dict) and isinstance(target.get(key), dict):
                apply(target[key], value)
            else:
                target[key] = value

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
