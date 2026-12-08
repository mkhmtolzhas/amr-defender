import math

from sim import Sim, field_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import Mode
from defender.entities.geometry import Pose


def test_no_pose_yet_means_stop() -> None:
    sim = Sim(
        robot=Pose(position=field_point(0.25, 0.0), theta=0.0),
        ball=field_point(0.8, 0.0),
        robot_visible=lambda t: False,
    )
    result = sim.run(1.0)
    assert all(d.mode is Mode.STOP and d.wheels.is_stop() for d in result.decisions)


def test_pose_loss_stops_within_timeout_plus_one_tick() -> None:
    c = get_config()
    lost_at = 1.0
    ball = field_point(0.8, 0.3)
    sim = Sim(
        robot=shadow_pose(field_point(0.8, -0.3)), ball=ball, robot_visible=lambda t: t < lost_at
    )
    result = sim.run(2.5)
    assert any(not d.wheels.is_stop() for d in result.decisions if d.t < lost_at)
    deadline = lost_at + c.timeouts.robot_pose_s + 2 / c.loop.rate_hz
    after = [d for d in result.decisions if d.t >= deadline]
    assert after and all(d.mode is Mode.STOP and d.wheels.is_stop() for d in after)
    assert any(
        d.transition and d.mode is Mode.STOP and d.reason == "pose_timeout"
        for d in result.decisions
    )


def test_target_never_beyond_post_for_ball_at_far_wall() -> None:
    c = get_config()
    lateral = c.field.goal_width / 2 + c.field.post_margin
    sim = Sim(robot=shadow_pose(field_point(0.7, 0.0)), ball=field_point(0.3, 0.48))
    result = sim.run(3.0)
    for decision, pose in zip(result.decisions, result.robot, strict=True):
        if decision.target is not None:
            assert abs(decision.target.position.y) <= lateral + 1e-9
        assert abs(pose.position.y) <= lateral + 0.01


def test_robot_behind_goal_line_returns_inside_without_getting_worse() -> None:
    sim = Sim(robot=Pose(position=field_point(-0.05, 0.1), theta=0.0), ball=field_point(0.8, 0.0))
    from defender.services.field_model import get_field_model

    zone = get_field_model()
    result = sim.run(2.0)
    modes = result.modes()
    assert Mode.RETURN_INSIDE.value in modes
    violations = [zone.outside_by(p.position) for p in result.robot]
    assert max(violations[1:]) <= violations[0] + 1e-6
    assert violations[-1] <= 0.0
    assert not math.isnan(violations[-1])
