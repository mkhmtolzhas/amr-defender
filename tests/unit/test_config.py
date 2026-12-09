import pytest
from conftest import Configure

from defender.core.config import ConfigError


def test_second_robot_has_its_own_ros_names(configure: Configure) -> None:
    ros = configure().ros
    assert ros.node_name == "defender2"
    assert ros.robot_pose_topic == "/vision/defender/pose"  # on the field with the defender marker
    assert ros.telemetry_prefix == "/defender2"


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
        {"motion": {"drive": "sideways"}},
        {"motion": {"transit_exit": 0.08, "transit_enter": 0.08}},
        {"motion": {"drive": "strafe"}, "arc": {"r_min": 0.14}},
        {"motion": {"drive": "strafe"}, "modes": {"clear": {"enabled": True}}},
    ],
)
def test_invalid_config_is_rejected(configure: Configure, overrides: dict) -> None:
    with pytest.raises(ConfigError):
        configure(overrides)


def test_holonomic_chassis_allows_variable_radius_and_clear(configure: Configure) -> None:
    config = configure(
        {
            "motion": {"drive": "holonomic"},
            "arc": {"r_min": 0.14},
            "modes": {"clear": {"enabled": True}},
        }
    )
    assert config.arc.r_min < config.arc.r_max
