import math
import random

import pytest

from defender.core.config import get_config, reset_factories
from defender.entities.world import ObjectKind
from defender.services.tracker import get_tracker

DT = 1 / 27


def test_constant_velocity_recovered_under_noise() -> None:
    tracker = get_tracker()
    rng = random.Random(1)
    for i in range(30):
        t = i * DT
        tracker.update_pose(
            ObjectKind.BALL, 0.5 - 0.6 * t + rng.gauss(0, 0.01), 0.1 + rng.gauss(0, 0.01), 0.0, t
        )
    ball = tracker.snapshot(29 * DT).ball
    assert ball is not None
    assert ball.velocity.x == pytest.approx(-0.6, abs=0.15)
    assert ball.velocity.y == pytest.approx(0.0, abs=0.15)


def test_single_outlier_does_not_change_velocity() -> None:
    tracker = get_tracker()
    for i in range(20):
        tracker.update_pose(ObjectKind.BALL, 0.3 - 0.5 * i * DT, 0.0, 0.0, i * DT)
    before = tracker.snapshot(19 * DT).ball
    tracker.update_pose(ObjectKind.BALL, 0.7, 0.4, 0.0, 20 * DT)
    after = tracker.snapshot(20 * DT).ball
    assert before is not None and after is not None
    assert (after.velocity - before.velocity).norm() <= 0.1 * before.velocity.norm()


def test_object_that_really_moved_is_reacquired() -> None:
    tracker = get_tracker()
    for i in range(10):
        tracker.update_pose(ObjectKind.BALL, 0.0, 0.0, 0.0, i * DT)
    for i in range(10, 14):
        tracker.update_pose(ObjectKind.BALL, 0.5, 0.3, 0.0, i * DT)
    ball = tracker.snapshot(13 * DT).ball
    assert ball is not None
    assert ball.position.x == pytest.approx(0.5, abs=0.02)


def test_theta_wrap_does_not_spike_angular_velocity() -> None:
    tracker = get_tracker()
    for i in range(20):
        theta = math.pi - 0.05 + 0.005 * i
        tracker.update_pose(ObjectKind.ROBOT, 0.0, 0.0, theta, i * DT)
    robot = tracker.snapshot(19 * DT).robot
    assert robot is not None
    assert abs(robot.angular_velocity) < 0.5


def test_body_offset_applied_along_heading() -> None:
    tracker = get_tracker()
    offset = get_config().robot.body_offset
    tracker.update_pose(ObjectKind.ROBOT, 0.0, 0.0, math.pi / 2, 0.0)
    robot = tracker.snapshot(0.0).robot
    assert robot is not None
    assert robot.position.x == pytest.approx(0.0, abs=1e-9)
    assert robot.position.y == pytest.approx(offset)


def test_stale_and_invalid_frames() -> None:
    tracker = get_tracker()
    tracker.update_pose(ObjectKind.BALL, float("nan"), 0.0, 0.0, 0.0)
    tracker.update_pose(ObjectKind.BALL, 5.0, 0.0, 0.0, 0.0)
    assert tracker.snapshot(0.0).ball is None
    tracker.update_pose(ObjectKind.BALL, 0.1, 0.0, 0.0, 0.0)
    assert tracker.snapshot(0.1).ball is not None
    assert tracker.snapshot(get_config().timeouts.ball_s + 0.01).ball is None


@pytest.fixture(params=["kalman", "regression"])
def filtered(request, configure):
    return configure({"tracking": {"filter": request.param}})


def test_both_filters_recover_a_constant_velocity(filtered) -> None:
    tracker = get_tracker()
    rng = random.Random(3)
    for i in range(30):
        t = i * DT
        tracker.update_pose(ObjectKind.BALL, -0.5 + 0.7 * t + rng.gauss(0, 0.004), 0.2, 0.0, t)
    ball = tracker.snapshot(29 * DT).ball
    assert ball is not None
    assert ball.velocity.x == pytest.approx(0.7, abs=0.1)


def test_ball_put_down_elsewhere_is_taken_after_two_agreeing_frames(filtered) -> None:
    tracker = get_tracker()
    for i in range(10):
        tracker.update_pose(ObjectKind.BALL, 0.0, 0.0, 0.0, i * DT)
    tracker.update_pose(ObjectKind.BALL, 0.5, 0.3, 0.0, 10 * DT)
    ball = tracker.snapshot(10 * DT).ball
    assert ball is not None and ball.position.x == pytest.approx(0.0, abs=0.01)
    tracker.update_pose(ObjectKind.BALL, 0.5, 0.3, 0.0, 11 * DT)
    ball = tracker.snapshot(11 * DT).ball
    assert ball is not None and ball.position.x == pytest.approx(0.5, abs=0.01)


def test_two_unrelated_outliers_do_not_move_the_ball(filtered) -> None:
    tracker = get_tracker()
    for i in range(10):
        tracker.update_pose(ObjectKind.BALL, 0.0, 0.0, 0.0, i * DT)
    tracker.update_pose(ObjectKind.BALL, 0.5, 0.3, 0.0, 10 * DT)
    tracker.update_pose(ObjectKind.BALL, -0.5, -0.3, 0.0, 11 * DT)
    ball = tracker.snapshot(11 * DT).ball
    assert ball is not None and ball.position.norm() < 0.01


def test_ball_predicted_into_a_side_wall_stops_there(filtered, configure) -> None:
    name = filtered.tracking.filter
    c = configure(
        {"field": {"wall_restitution": 0.1}, "tracking": {"filter": name, "vision_delay_s": 0.2}}
    )
    tracker = get_tracker()
    wall = c.field.width / 2
    for i in range(10):
        t = i * DT
        tracker.update_pose(ObjectKind.BALL, 0.0, wall - 0.3 + 1.0 * t, 0.0, t)
    ball = tracker.snapshot(9 * DT + 0.25).ball
    assert ball is not None
    assert wall - 0.05 <= ball.position.y <= wall
    assert -0.15 < ball.velocity.y < 0.0


def test_ball_predicted_into_the_goal_mouth_is_not_reflected(configure) -> None:
    c = configure({"tracking": {"vision_delay_s": 0.2}})
    tracker = get_tracker()
    line = c.field.length / 2
    for i in range(10):
        t = i * DT
        tracker.update_pose(ObjectKind.BALL, -line + 0.3 - 1.0 * t, 0.0, 0.0, t)
    ball = tracker.snapshot(9 * DT + 0.25).ball
    assert ball is not None
    assert ball.position.x < -line + 0.05
    assert ball.velocity.x < 0.0


def _velocity_errors(name: str, configure) -> list[float]:
    """Field-like frames: 9.5 per second at irregular gaps, arrival late by network jitter."""
    configure({"tracking": {"filter": name}})
    errors = []
    for seed in range(20):
        reset_factories()
        tracker = get_tracker()
        rng = random.Random(seed)
        vx, vy = rng.uniform(-0.6, 0.6), rng.uniform(-0.35, 0.35)
        t, last = 0.0, -1.0
        while t < 1.2:
            last = max(last, t + rng.expovariate(1 / 0.03))
            x, y = vx * t + rng.gauss(0, 0.004), vy * t + rng.gauss(0, 0.004)
            tracker.update_pose(ObjectKind.BALL, x, y, 0.0, last)
            ball = tracker.snapshot(last).ball
            if t > 0.4 and ball is not None:
                errors.append(math.hypot(ball.velocity.x - vx, ball.velocity.y - vy))
            t += min(0.42, 0.1 * math.exp(rng.gauss(0, 0.46)))
    return sorted(errors)


def test_kalman_keeps_velocity_closer_on_late_bunched_frames(configure) -> None:
    kalman = _velocity_errors("kalman", configure)
    regression = _velocity_errors("regression", configure)
    tail = int(len(kalman) * 0.9)
    assert kalman[tail] < regression[tail]
    assert kalman[tail] < 0.2
