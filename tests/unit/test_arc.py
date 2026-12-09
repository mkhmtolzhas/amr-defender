import math
from dataclasses import replace

import pytest
from sim import field_point

from defender.core.config import get_config
from defender.entities.geometry import v2
from defender.services.arc import get_arc_model


@pytest.mark.usefixtures("holonomic")
def test_radius_monotonic_and_bounded() -> None:
    c = get_config().arc
    arcs = get_arc_model()
    radii = []
    arc = arcs.initial()
    for step in range(400):
        depth = 1.2 - step * 0.003
        arc = arcs.update(arc, field_point(depth, 0.0), frozen=False)
        radii.append(arc.radius)
    assert radii == sorted(radii, reverse=True)
    assert radii[-1] < c.r_max
    assert all(c.r_min - 1e-9 <= r <= c.r_max + 1e-9 for r in radii)


def test_radius_kept_while_ball_inside_arc() -> None:
    c = get_config()
    arcs = get_arc_model()
    arc = arcs.initial()
    inside = field_point(c.arc.r_max + c.robot.radius - 0.05, 0.0)
    assert arcs.update(arc, inside, frozen=False).radius == arc.radius


def test_frozen_radius_does_not_change() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    assert arcs.update(arc, field_point(0.1, 0.0), frozen=True).radius == arc.radius


def test_shadow_lies_on_ball_goal_line() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    ball = field_point(0.6, 0.1)
    shadow = arcs.shadow(arc, ball)
    assert (shadow - arc.center).norm() == pytest.approx(arc.radius)
    assert (shadow - arc.center).cross(ball - arc.center) == pytest.approx(0.0, abs=1e-12)


def test_working_part_respects_lateral_limit_and_depth() -> None:
    c = get_config()
    arcs = get_arc_model()
    for radius in (c.arc.r_min, c.arc.r_max):
        arc = replace(arcs.initial(), radius=radius)
        for phi in (-math.pi, -1.0, 0.0, 1.0, math.pi):
            p = arcs.point_at(arc, phi)
            assert abs(p.y) <= arc.lateral_limit + 1e-9
            assert (p - arc.center).dot(v2(-c.field.own_goal_side, 0)) >= c.robot.radius - 1e-9


def test_ball_at_goal_centre_is_not_degenerate() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    p = arcs.shadow(arc, arc.center)
    assert math.isfinite(p.x) and math.isfinite(p.y)
    assert p == arcs.point_at(arc, 0.0)


def test_nearest_and_distance() -> None:
    arcs = get_arc_model()
    arc = arcs.initial()
    far = field_point(0.6, 0.0)
    assert arcs.distance_from(arc, far) == pytest.approx(0.6 - arc.radius)
