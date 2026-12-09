import pytest
from sim import Sim, field_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import ClearPhase, Mode
from defender.entities.geometry import Pose, v2
from defender.services.arc import get_arc_model

pytestmark = pytest.mark.needs_forward

FAR_HITTER = Pose(position=v2(0.6, 0.0), theta=3.14)


def depth(point) -> float:
    c = get_config()
    return -c.field.own_goal_side * (point.x - c.field.own_goal_side * c.field.length / 2)


def test_slow_ball_in_zone_is_cleared_towards_wall_then_retreat() -> None:
    ball = field_point(0.34, 0.1)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=FAR_HITTER)
    sim.run(5.0)
    phases = [d.clear_phase for d in sim.result.decisions if d.mode is Mode.CLEAR]
    assert (
        ClearPhase.APPROACH in phases and ClearPhase.PUSH in phases and ClearPhase.RETREAT in phases
    )
    assert not sim.result.goals
    retreat = next(i for i, p in enumerate(phases) if p is ClearPhase.RETREAT)
    start = next(i for i, d in enumerate(sim.result.decisions) if d.mode is Mode.CLEAR)
    pushed = sim.result.ball[start + retreat]
    assert depth(pushed) > depth(ball)
    assert pushed.y > ball.y
    assert sim.result.decisions[-1].mode in (Mode.SHADOW, Mode.RECOVER)
    assert get_arc_model().distance_from(sim.usecase.arc, sim.robot.position) < 0.05


def test_hitter_nearby_blocks_clearing() -> None:
    ball = field_point(0.34, 0.1)
    near = Pose(position=ball + v2(0.3, 0.0), theta=3.14)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=near)
    sim.run(3.0)
    assert Mode.CLEAR.value not in sim.result.modes()


def test_hitter_approaching_aborts_clearing() -> None:
    ball = field_point(0.34, 0.1)
    sim = Sim(robot=shadow_pose(ball), ball=ball, hitter=FAR_HITTER)
    sim.run(1.0, until=lambda s: s.result.decisions[-1].mode is Mode.CLEAR)
    assert sim.result.decisions[-1].mode is Mode.CLEAR
    assert sim.ball is not None
    sim.hitter = Pose(position=sim.ball + v2(0.2, 0.0), theta=3.14)
    sim.run(0.2)
    assert sim.result.decisions[-1].mode is not Mode.CLEAR


def test_ball_between_robot_and_goal_is_never_cleared() -> None:
    ball = field_point(0.16, 0.05)
    robot = Pose(position=field_point(0.32, 0.05), theta=3.14)
    sim = Sim(robot=robot, ball=ball, hitter=FAR_HITTER)
    sim.run(3.0)
    assert Mode.CLEAR.value not in sim.result.modes()
    assert not sim.result.goals
    assert min(depth(b) for b in sim.result.ball) >= depth(ball) - 0.005


def test_no_hitter_data_means_no_clearing_by_default() -> None:
    ball = field_point(0.34, 0.1)
    sim = Sim(robot=shadow_pose(ball), ball=ball)
    sim.run(3.0)
    assert Mode.CLEAR.value not in sim.result.modes()
