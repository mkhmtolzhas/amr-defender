import pytest
from sim import field_point, goal_point

from defender.core.config import get_config
from defender.entities.geometry import ZERO, Pose, Vec2, v2
from defender.entities.world import TrackedObject
from defender.services.arc import get_arc_model
from defender.services.predictor import get_predictor


def ball(position: Vec2, velocity: Vec2) -> TrackedObject:
    return TrackedObject(
        pose=Pose(position=position, theta=0.0), velocity=velocity, angular_velocity=0.0, stamp=0.0
    )


def towards(start: Vec2, end: Vec2, speed: float) -> Vec2:
    return (end - start).unit() * speed


def test_shot_on_goal_crossing_point() -> None:
    start = field_point(0.7, 0.2)
    threat = get_predictor().shot_on_goal(ball(start, towards(start, goal_point(0.5), 0.8)), 0.0)
    assert threat is not None
    assert threat.crossing.y == pytest.approx(goal_point(0.5).y)
    assert threat.time_to_line == pytest.approx((goal_point(0.5) - start).norm() / 0.8)


def test_wide_shot_and_ball_moving_away_are_not_threats() -> None:
    c = get_config()
    start = field_point(0.7, 0.0)
    wide = v2(
        c.field.own_goal_side * c.field.length / 2,
        c.field.goal_width / 2 + c.field.post_margin + 0.05,
    )
    predictor = get_predictor()
    assert (
        predictor.shot_on_goal(ball(start, towards(start, wide, 0.8)), c.field.post_margin) is None
    )
    assert predictor.shot_on_goal(ball(start, towards(goal_point(0.0), start, 0.8)), 0.1) is None
    assert predictor.shot_on_goal(ball(start, ZERO), 0.1) is None


def test_interception_point_on_arc_and_reachability() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    start = field_point(0.8, 0.0)
    b = ball(start, towards(start, goal_point(0.0), 0.5))
    predictor = get_predictor()
    near = predictor.interception(b, arcs.point_at(arc, 0.0), arc)
    assert near is not None and near.reachable
    assert (near.point - arc.center).norm() == pytest.approx(arc.radius)
    far = predictor.interception(b, arcs.point_at(arc, 0.8), arc)
    fast = predictor.interception(
        ball(start, towards(start, goal_point(0.0), 5.0)), arcs.point_at(arc, 0.8), arc
    )
    assert far is not None and fast is not None
    assert fast.ball_time < far.ball_time
    assert not fast.reachable


def test_kick_line_in_mouth() -> None:
    predictor = get_predictor()
    b = field_point(0.4, 0.0)
    to_goal = (goal_point(0.0) - b).angle()
    assert predictor.kick_line_in_mouth(b, to_goal, 0.0)
    assert not predictor.kick_line_in_mouth(b, to_goal + 1.2, 0.0)
