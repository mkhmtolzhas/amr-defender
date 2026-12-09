"""TankController: the one-bridge chassis with a channel per side drives nose-on and turns."""

import itertools
import math

import pytest

from defender.core.config import get_config
from defender.entities.decision import Mode, Target
from defender.entities.geometry import ZERO, Pose, v2, wrap_angle
from defender.entities.world import TrackedObject
from defender.services.arc import get_arc_model
from defender.services.motion import TankController, get_motion_controller

DT = 1 / 30

pytestmark = pytest.mark.usefixtures("tank")


def tracked(pose: Pose) -> TrackedObject:
    return TrackedObject(pose=pose, velocity=ZERO, angular_velocity=0.0, stamp=0.0)


def drive(target: Target, pose: Pose, ticks: int) -> tuple[Pose, list[float], list[float]]:
    """Integrate the commands exactly as the side channels would: body y is dropped."""
    motion, arc = get_motion_controller(), get_arc_model().initial()
    vys, headings = [], []
    for _ in range(ticks):
        twist = motion.command(tracked(pose), target, arc, DT)
        vys.append(twist.vy)
        world = v2(twist.vx, 0.0).rotated(pose.theta)
        pose = Pose(position=pose.position + world * DT, theta=pose.theta + twist.omega * DT)
        headings.append(pose.theta)
    return pose, vys, headings


def test_tank_drive_selects_tank_controller() -> None:
    assert get_config().motion.drive == "tank"
    assert isinstance(get_motion_controller(), TankController)


def test_goal_to_the_side_is_reached_nose_on_then_faces_target_heading() -> None:
    target = Target(position=v2(0.0, 0.25), heading=0.0, source=Mode.SHADOW)
    pose, vys, headings = drive(target, Pose(position=v2(0.0, 0.0), theta=0.0), 90)
    assert all(vy == 0.0 for vy in vys)
    assert max(abs(h) for h in headings) > math.radians(60)
    assert (pose.position - target.position).norm() < get_config().motion.transit_exit + 0.005
    assert abs(wrap_angle(pose.theta)) < get_config().modes.heading_deadband + 0.02


def test_goal_straight_ahead_is_reached_without_turning() -> None:
    target = Target(position=v2(0.3, 0.0), heading=0.0, source=Mode.RECOVER)
    pose, _, headings = drive(target, Pose(position=v2(0.0, 0.0), theta=0.0), 60)
    assert max(abs(h) for h in headings) < 0.05
    assert (pose.position - target.position).norm() < 0.01


def test_goal_behind_is_reached_tail_first() -> None:
    target = Target(position=v2(-0.3, 0.0), heading=0.0, source=Mode.RECOVER)
    pose, _, headings = drive(target, Pose(position=v2(0.0, 0.0), theta=0.0), 60)
    assert max(abs(h) for h in headings) < 0.05
    assert (pose.position - target.position).norm() < 0.01


def test_side_does_not_flip_when_goal_is_square_to_the_side() -> None:
    target = Target(position=v2(0.0, 0.3), heading=math.pi / 2, source=Mode.RECOVER)
    _, _, headings = drive(target, Pose(position=v2(0.0, 0.0), theta=0.0), 30)
    turns = [b - a for a, b in itertools.pairwise(headings) if abs(b - a) > 1e-6]
    assert all(t > 0 for t in turns) or all(t < 0 for t in turns)


def test_hold_position_only_turns() -> None:
    target = Target(position=v2(1, 1), heading=1.0, source=Mode.INTERCEPT, hold_position=True)
    twist = get_motion_controller().command(
        tracked(Pose(position=v2(0, 0), theta=0.0)), target, get_arc_model().initial(), DT
    )
    assert twist.vx == 0.0 and twist.vy == 0.0
    assert twist.omega > 0


def test_near_goal_to_the_side_is_reached_after_stall() -> None:
    """A goal nearer than `transit_enter` but off the nose is not left short of for good."""
    c = get_config().motion
    target = Target(position=v2(0.0, 0.05), heading=0.0, source=Mode.SHADOW)
    assert c.transit_exit < 0.05 < c.transit_enter
    pose, _, headings = drive(target, Pose(position=v2(0.0, 0.0), theta=0.0), 90)
    assert max(abs(h) for h in headings) > math.radians(45)
    assert (pose.position - target.position).norm() < c.transit_exit + 0.005
    assert abs(wrap_angle(pose.theta)) < get_config().modes.heading_deadband + 0.02
