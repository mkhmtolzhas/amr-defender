"""MotionHistory and the delayed tracker: a late vision pose is carried forward to now."""

import math

import pytest

from defender.entities.decision import BodyTwist
from defender.entities.geometry import Pose, v2, wrap_angle
from defender.entities.world import ObjectKind
from defender.services.motion_history import MotionHistory, get_motion_history
from defender.services.tracker import get_tracker

TICK = 1 / 30


def twist(vx: float = 0.0, vy: float = 0.0, omega: float = 0.0) -> BodyTwist:
    return BodyTwist(vx=vx, vy=vy, omega=omega)


def stream(history: MotionHistory, command: BodyTwist, start: float, end: float) -> None:
    """The same command every tick, as the control loop sends it."""
    for i in range(round((end - start) / TICK)):
        history.record(start + i * TICK, command)


def test_straight_commands_carry_the_pose_after_the_actuation_delay() -> None:
    history = MotionHistory(actuation_delay=0.05, horizon=2.0)
    history.record(0.0, twist(vx=0.5))
    pose = history.advance(Pose(position=v2(0.0, 0.0), theta=math.pi / 2), 0.0, 0.25)
    assert pose.position.x == pytest.approx(0.0, abs=1e-9)
    assert pose.position.y == pytest.approx(0.5 * 0.20)


def test_turn_and_drive_follow_an_arc() -> None:
    history = MotionHistory(actuation_delay=0.0, horizon=2.0)
    stream(history, twist(vx=0.3, omega=math.pi), 0.0, 1.0)
    pose = history.advance(Pose(position=v2(0.0, 0.0), theta=0.0), 0.0, 1.0)
    radius = 0.3 / math.pi
    assert wrap_angle(pose.theta - math.pi) == pytest.approx(0.0, abs=1e-6)
    assert pose.position.x == pytest.approx(0.0, abs=1e-3)
    assert pose.position.y == pytest.approx(2 * radius, abs=1e-3)


def test_wheels_stop_when_commands_stop_coming() -> None:
    history = MotionHistory(actuation_delay=0.0, horizon=2.0, watchdog=0.25)
    stream(history, twist(vx=0.4), 0.0, 0.5)
    last = 0.5 - TICK
    assert history.twist_at(last + 0.2).vx == 0.4
    assert history.twist_at(last + 0.3).vx == 0.0
    pose = history.advance(Pose(position=v2(0.0, 0.0), theta=0.0), 0.0, 2.0)
    assert pose.position.x == pytest.approx(0.4 * (last + 0.25), abs=1e-6)


def test_the_latest_command_in_effect_wins_and_old_ones_are_dropped() -> None:
    history = MotionHistory(actuation_delay=0.1, horizon=0.5)
    for i in range(30):
        history.record(i / 10, twist(vx=float(i)))
    assert history.twist_at(2.95).vx == 28.0
    assert history.twist_at(0.0).vx == 0.0
    assert len(history._log) < 10


def test_delayed_robot_frame_is_carried_by_the_commands(configure) -> None:
    c = configure({"tracking": {"vision_delay_s": 0.2, "actuation_delay_s": 0.0}})
    tracker, history = get_tracker(), get_motion_history()
    stream(history, twist(vx=0.4), 0.0, 0.3)
    tracker.update_pose(ObjectKind.ROBOT, 0.0, 0.0, 0.0, 0.25)
    robot = tracker.snapshot(0.25).robot
    assert robot is not None
    assert robot.position.x == pytest.approx(c.robot.body_offset + 0.4 * 0.2, abs=1e-6)
    assert robot.velocity.x == pytest.approx(0.4)


def test_delayed_ball_is_extrapolated_by_its_velocity_and_timeouts_count_from_arrival(
    configure,
) -> None:
    c = configure({"tracking": {"vision_delay_s": 0.2, "max_extrapolation_s": 0.1}})
    tracker = get_tracker()
    for i in range(6):
        t = i * 0.1
        tracker.update_pose(ObjectKind.BALL, 0.5 * t, 0.0, 0.0, t)
    ball = tracker.snapshot(0.5).ball
    assert ball is not None
    assert ball.position.x == pytest.approx(0.25 + 0.5 * 0.2, abs=0.01)
    assert tracker.snapshot(0.5 + c.timeouts.ball_s - 0.01).ball is not None
    assert tracker.snapshot(0.5 + c.timeouts.ball_s + 0.01).ball is None


def test_robot_frame_only_corrects_the_pose_predicted_from_the_commands(configure) -> None:
    c = configure({"tracking": {"vision_delay_s": 0.1, "vision_weight": 0.5}})
    tracker, history = get_tracker(), get_motion_history()
    offset = c.robot.body_offset
    stream(history, twist(vx=0.5), 0.0, 0.6)
    tracker.update_pose(ObjectKind.ROBOT, 0.0 - offset, 0.0, 0.0, 0.1)
    # Captured at 0.2; the commands say x = 0.1 there, vision says 0.14: halfway is 0.12.
    tracker.update_pose(ObjectKind.ROBOT, 0.14 - offset, 0.0, 0.0, 0.3)
    robot = tracker.snapshot(0.3).robot
    assert robot is not None
    assert robot.position.x == pytest.approx(0.12 + 0.5 * 0.1, abs=1e-6)


def test_robot_coasts_on_its_commands_past_the_pose_timeout(configure) -> None:
    c = configure({"tracking": {"vision_delay_s": 0.1, "coast_s": 0.3}})
    tracker = get_tracker()
    tracker.update_pose(ObjectKind.ROBOT, 0.0, 0.0, 0.0, 0.1)
    last = 0.1 + c.timeouts.robot_pose_s
    assert tracker.snapshot(last + 0.29).robot is not None
    assert tracker.snapshot(last + 0.31).robot is None
    configure({"tracking": {"vision_delay_s": 0.0, "coast_s": 0.3}})
    tracker = get_tracker()
    tracker.update_pose(ObjectKind.ROBOT, 0.0, 0.0, 0.0, 0.0)
    assert tracker.snapshot(c.timeouts.robot_pose_s + 0.01).robot is None
