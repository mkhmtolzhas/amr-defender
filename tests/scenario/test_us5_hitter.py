import itertools
import math

from sim import Sim, field_point, goal_point, shadow_pose

from defender.entities.decision import Mode
from defender.entities.geometry import Pose, heading_vector
from defender.services.arc import get_arc_model


def hitter_behind(ball, aim) -> Pose:
    direction = (aim - ball).angle()
    return Pose(position=ball - heading_vector(direction) * 0.08, theta=direction)


def test_hitter_aiming_at_post_is_blocked_on_its_line() -> None:
    ball = field_point(0.55, 0.15)
    aim = goal_point(-0.8)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=hitter_behind(ball, aim))
    sim.run(2.0)
    assert sim.result.decisions[-1].mode is Mode.BLOCK_HITTER
    arc = sim.usecase.arc
    expected = get_arc_model().intersect_ray(arc, ball, heading_vector((aim - ball).angle()))
    assert expected is not None
    assert (sim.robot.position - expected).norm() < 0.03


def test_hitter_aiming_wide_keeps_shadow() -> None:
    ball = field_point(0.55, 0.15)
    hitter = hitter_behind(ball, field_point(0.0, 0.48))
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=hitter)
    sim.run(1.5)
    assert Mode.BLOCK_HITTER.value not in sim.result.modes()


def test_turning_hitter_is_followed_without_flapping() -> None:
    ball = field_point(0.55, 0.0)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=hitter_behind(ball, goal_point(-0.6)))
    for step in range(60):
        aim = goal_point(-0.6 + step * 0.02)
        sim.hitter = hitter_behind(ball, aim)
        sim.run(1 / 30)
    sim.run(1.0)
    modes = sim.result.modes()
    changes = sum(1 for a, b in itertools.pairwise(modes) if a != b)
    assert changes <= 3
    assert modes[-1] == Mode.BLOCK_HITTER.value


def test_stale_hitter_falls_back_to_shadow() -> None:
    ball = field_point(0.55, 0.15)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=hitter_behind(ball, goal_point(-0.8)))
    sim.run(1.0)
    sim.hitter = None
    sim.run(2.0)
    assert sim.result.decisions[-1].mode is Mode.SHADOW
    assert math.isfinite(sim.robot.position.x)
