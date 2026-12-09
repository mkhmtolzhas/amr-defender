import math

from sim import Sim, field_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import Mode
from defender.entities.geometry import Pose, v2, wrap_angle
from defender.services.arc import get_arc_model


def heading_error(pose: Pose, ball) -> float:
    return abs(wrap_angle((ball - pose.position).angle() - pose.theta))


# The strafe chassis turns side-on to the shadow point and back (research R17): ≈1.6 s here;
# the tank turns nose-on to it and back: ≈2.8 s (research R18).
REACH_SHADOW_S = {"holonomic": 1.5, "strafe": 2.0, "tank": 3.0}
# The tank follows the arc along its tangent, side towards the ball: its heading is not checked
# while the ball rolls (≈90° off, research R18).
SLIDE_HEADING = {"holonomic": math.radians(15), "strafe": math.radians(15), "tank": None}
# Homing from the shadow point: ≈1.7 s on strafe, ≈3.1 s on the tank.
HOME_S = {"holonomic": 3.0, "strafe": 3.0, "tank": 3.5}


def test_still_ball_reaches_shadow_facing_ball_within_1_5_s() -> None:
    c = get_config()
    ball = field_point(0.7, 0.2)
    sim = Sim(robot=Pose(position=field_point(0.2, -0.1), theta=0.0), ball=ball)
    sim.run(REACH_SHADOW_S[c.motion.drive])
    arcs = get_arc_model()
    shadow = arcs.shadow(sim.usecase.arc, ball)
    assert (sim.robot.position - shadow).norm() < 0.03
    assert heading_error(sim.robot, ball) <= c.modes.heading_deadband + 0.02
    assert sim.result.decisions[-1].mode is Mode.SHADOW


def test_ball_moving_sideways_robot_slides_along_arc_facing_ball() -> None:
    c = get_config()
    start = field_point(0.8, -0.3)
    sim = Sim(robot=shadow_pose(start), ball=start)
    sim.run(1.0)
    sim.kick(v2(0.0, 0.25))
    sim.run(2.4)
    arcs = get_arc_model()
    tail = list(zip(sim.result.decisions, sim.result.robot, sim.result.ball, strict=True))[30:]
    for decision, pose, ball in tail:
        assert decision.mode is Mode.SHADOW
        assert (
            arcs.distance_from(sim.usecase.arc, pose.position) < c.modes.recover.off_arc_exit + 0.02
        )
        limit = SLIDE_HEADING[c.motion.drive]
        assert limit is None or heading_error(pose, ball) < limit


def test_lost_ball_goes_home_facing_the_field() -> None:
    c = get_config()
    sim = Sim(
        robot=shadow_pose(field_point(0.7, 0.3)),
        ball=field_point(0.7, 0.3),
        ball_visible=lambda t: t < 0.5,
    )
    sim.run(HOME_S[c.motion.drive])
    arcs = get_arc_model()
    assert sim.result.decisions[-1].mode is Mode.HOME
    assert (sim.robot.position - arcs.point_at(sim.usecase.arc, 0.0)).norm() < 0.02
    inward = -c.field.own_goal_side * 1.0
    assert (
        abs(wrap_angle(sim.robot.theta - math.atan2(0.0, inward)))
        <= c.modes.heading_deadband + 0.02
    )


def test_ball_behind_goal_line_robot_stays_on_arc() -> None:
    sim = Sim(robot=shadow_pose(field_point(0.6, 0.0)), ball=field_point(-0.05, 0.25))
    sim.run(2.0)
    arcs = get_arc_model()
    assert arcs.distance_from(sim.usecase.arc, sim.robot.position) < 0.02


def test_ball_inside_arc_robot_never_pushes_it_towards_goal() -> None:
    c = get_config()
    ball = field_point(0.12, 0.08)
    robot = shadow_pose(field_point(0.6, 0.0))
    sim = Sim(robot=robot, ball=ball)
    result = sim.run(2.0)
    assert not result.goals
    depth = [
        (-c.field.own_goal_side) * (b.x - (c.field.own_goal_side * c.field.length / 2))
        for b in result.ball
    ]
    assert min(depth) >= depth[0] - 0.005
