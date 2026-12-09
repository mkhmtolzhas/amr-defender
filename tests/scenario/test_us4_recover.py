import math

import pytest
from sim import Sim, field_point, goal_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import Mode
from defender.entities.geometry import Pose, wrap_angle
from defender.services.arc import get_arc_model
from defender.services.field_model import get_field_model

# The tank stops short of the shadow point it cannot reach nose-on and closes the gap in transit
# after `STALL_S`: ≈2.65 s here (research R18).
RECOVER_S = {"holonomic": 2.5, "strafe": 2.5, "tank": 3.0}


@pytest.mark.parametrize(("radial", "along"), [(0.12, 0.0), (-0.1, 0.0), (0.1, 0.12)])
def test_knocked_off_arc_returns_then_shadows(radial: float, along: float) -> None:
    ball = field_point(0.8, 0.1)
    home = shadow_pose(ball)
    arc_center = goal_point(0.0)
    out = (home.position - arc_center).unit()
    knocked = Pose(
        position=home.position + out * radial + out.rotated(1.5708) * along, theta=home.theta + 0.8
    )
    sim = Sim(robot=knocked, ball=ball)
    sim.run(RECOVER_S[get_config().motion.drive])
    modes = sim.result.modes()
    assert Mode.RECOVER.value in modes
    assert modes[-1] == Mode.SHADOW.value
    assert get_arc_model().distance_from(sim.usecase.arc, sim.robot.position) < 0.03
    assert abs(wrap_angle((ball - sim.robot.position).angle() - sim.robot.theta)) < math.radians(6)


def test_shot_during_recovery_switches_to_intercept() -> None:
    ball = field_point(0.8, 0.0)
    knocked = Pose(position=field_point(0.37, -0.05), theta=0.0)
    sim = Sim(robot=knocked, ball=ball)
    sim.run(0.4)
    assert sim.result.decisions[-1].mode is Mode.RECOVER
    sim.kick((goal_point(0.3) - ball).unit() * 0.7)
    sim.run(0.5)
    assert Mode.INTERCEPT.value in sim.result.modes()


def test_robot_in_goal_never_gets_further_out() -> None:
    zone = get_field_model()
    sim = Sim(robot=Pose(position=field_point(0.03, 0.12), theta=1.0), ball=field_point(0.7, -0.2))
    sim.run(2.0)
    outside = [zone.outside_by(p.position) for p in sim.result.robot]
    assert max(outside[1:]) <= outside[0] + 1e-6
    assert outside[-1] <= 0.0
