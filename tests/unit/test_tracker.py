import math
import random

import pytest

from defender.core.config import get_config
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
