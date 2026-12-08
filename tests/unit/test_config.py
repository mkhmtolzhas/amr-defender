import pytest
from conftest import Configure

from defender.core.config import ConfigError


def test_contract_example_loads(configure: Configure) -> None:
    config = configure()
    assert config.field.own_goal_side == -1
    assert config.wheels.slew_per_tick == 0.25


@pytest.mark.parametrize(
    "overrides",
    [
        {"arc": {"r_min": 0.3, "r_max": 0.2}},
        {"modes": {"intercept": {"v_exit": 0.5, "v_enter": 0.4}}},
        {"field": {"own_goal_side": 0}},
        {"field": {"colour": "green"}},
        {"arc": {"r_min": 0.05}},
        {"wheels": {"slew_per_tick": 0.0}},
        {"loop": {"rate_hz": 20}},
        {"modes": {"clear": {"hitter_abort": 0.6, "hitter_min": 0.5}}},
    ],
)
def test_invalid_config_is_rejected(configure: Configure, overrides: dict) -> None:
    with pytest.raises(ConfigError):
        configure(overrides)
