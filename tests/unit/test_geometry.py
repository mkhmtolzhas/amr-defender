import math

import pytest

from defender.entities.geometry import Pose, v2
from defender.services.geometry import (
    angle_error,
    closest_point_on_segment,
    ray_circle,
    ray_line_x,
    wrap_angle,
)


@pytest.mark.parametrize(
    ("angle", "expected"),
    [
        (0.0, 0.0),
        (math.pi, math.pi),
        (-math.pi, math.pi),
        (3 * math.pi, math.pi),
        (7.0, 7.0 - 2 * math.pi),
    ],
)
def test_wrap_angle(angle: float, expected: float) -> None:
    assert wrap_angle(angle) == pytest.approx(expected)


def test_pose_theta_is_normalised() -> None:
    assert Pose(position=v2(0, 0), theta=-math.pi).theta == pytest.approx(math.pi)


def test_angle_error_takes_short_way() -> None:
    assert angle_error(math.radians(170), math.radians(-170)) == pytest.approx(math.radians(-20))


def test_ray_circle_hits_front_then_back() -> None:
    ts = ray_circle(v2(-2, 0), v2(1, 0), v2(0, 0), 1.0)
    assert ts == pytest.approx([1.0, 3.0])


def test_ray_circle_from_inside_only_forward() -> None:
    assert ray_circle(v2(0, 0), v2(1, 0), v2(0, 0), 1.0) == pytest.approx([1.0])


def test_ray_circle_miss() -> None:
    assert ray_circle(v2(-2, 2), v2(1, 0), v2(0, 0), 1.0) == []


def test_ray_line_x() -> None:
    hit = ray_line_x(v2(0, 0), v2(-1, 0.5), -0.8)
    assert hit is not None
    t, point = hit
    assert t == pytest.approx(0.8)
    assert point.y == pytest.approx(0.4)
    assert ray_line_x(v2(0, 0), v2(1, 0), -0.8) is None


def test_closest_point_on_segment_clamps() -> None:
    assert closest_point_on_segment(v2(5, 1), v2(0, 0), v2(2, 0)) == v2(2, 0)
    assert closest_point_on_segment(v2(1, 1), v2(0, 0), v2(2, 0)) == v2(1, 0)
