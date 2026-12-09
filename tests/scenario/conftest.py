"""Every scenario runs on every chassis: four driven wheels and both one-bridge wirings."""

import pytest
from conftest import CHASSIS, Configure

from defender.core.config import DefenderConfig


@pytest.fixture(autouse=True, params=sorted(CHASSIS))
def default_config(request: pytest.FixtureRequest, configure: Configure) -> DefenderConfig:
    if request.param == "strafe" and request.node.get_closest_marker("needs_forward"):
        pytest.skip("needs forward motion; the strafe chassis cannot push along its axis")
    return configure(CHASSIS[request.param])
