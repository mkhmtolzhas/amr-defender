import math

import pytest

from defender.core.config import get_config
from defender.entities.decision import Mode, Target
from defender.entities.geometry import ZERO, Pose, v2
from defender.entities.world import TrackedObject
from defender.services.arc import get_arc_model
from defender.services.motion import get_motion_controller

DT = 1 / 30

pytestmark = pytest.mark.usefixtures("holonomic")


def robot_at(x: float, y: float, theta: float, omega: float = 0.0) -> TrackedObject:
    return TrackedObject(
        pose=Pose(position=v2(x, y), theta=theta), velocity=ZERO, angular_velocity=omega, stamp=0.0
    )


def test_no_turn_inside_deadband() -> None:
    c = get_config()
    target = Target(position=v2(0, 0), heading=c.modes.heading_deadband * 0.5, source=Mode.SHADOW)
    twist = get_motion_controller().command(
        robot_at(0, 0, 0), target, get_arc_model().initial(), DT
    )
    assert twist.omega == 0.0


def test_turns_short_way_and_does_not_flip_near_pi() -> None:
    motion = get_motion_controller()
    arc = get_arc_model().initial()
    first = motion.command(
        robot_at(0, 0, 0),
        Target(position=v2(0, 0), heading=math.radians(170), source=Mode.SHADOW),
        arc,
        DT,
    )
    assert first.omega > 0
    noisy = motion.command(
        robot_at(0, 0, 0),
        Target(position=v2(0, 0), heading=math.radians(-178), source=Mode.SHADOW),
        arc,
        DT,
    )
    assert noisy.omega > 0


def test_speed_and_acceleration_limits() -> None:
    c = get_config().motion
    motion = get_motion_controller()
    arc = get_arc_model().initial()
    target = Target(position=v2(5, 5), heading=0.0, source=Mode.RECOVER)
    previous = 0.0
    for _ in range(60):
        twist = motion.command(robot_at(0, 0, 0), target, arc, DT)
        speed = math.hypot(twist.vx, twist.vy)
        assert speed - previous <= c.a_max * DT + 1e-9
        assert math.hypot(twist.vx / c.v_max_forward, twist.vy / c.v_max_lateral) <= 1 + 1e-9
        previous = speed


def test_follow_arc_does_not_drift_off_the_circle() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    motion = get_motion_controller()
    start, goal = arcs.point_at(arc, -0.6), arcs.point_at(arc, 0.6)
    pose = Pose(position=start, theta=0.0)
    target = Target(position=goal, heading=0.0, source=Mode.SHADOW, follow_arc=True)
    worst = 0.0
    for _ in range(120):
        twist = motion.command(
            TrackedObject(pose=pose, velocity=ZERO, angular_velocity=0.0, stamp=0.0),
            target,
            arc,
            DT,
        )
        world = v2(twist.vx, twist.vy).rotated(pose.theta)
        pose = Pose(position=pose.position + world * DT, theta=pose.theta + twist.omega * DT)
        worst = max(worst, abs((pose.position - arc.center).norm() - arc.radius))
    assert worst < 0.01
    assert (pose.position - goal).norm() < 0.02


def test_hold_position_only_turns() -> None:
    target = Target(position=v2(1, 1), heading=1.0, source=Mode.INTERCEPT, hold_position=True)
    twist = get_motion_controller().command(
        robot_at(0, 0, 0), target, get_arc_model().initial(), DT
    )
    assert twist.vx == pytest.approx(0) and twist.vy == pytest.approx(0)
    assert twist.omega > 0
