import pytest
from sim import field_point

from defender.core.config import get_config
from defender.entities.decision import Mode, Target
from defender.services.field_model import get_field_model


def test_clamp_keeps_target_in_front_of_goal_and_inside_posts() -> None:
    c = get_config()
    zone = get_field_model()
    target = Target(position=field_point(-0.2, 0.45), heading=0.0, source=Mode.SHADOW)
    clamped = zone.clamp(target).position
    lateral = c.field.goal_width / 2 + c.field.post_margin
    assert abs(clamped.y) == pytest.approx(lateral)
    assert zone.outside_by(clamped) == pytest.approx(0.0, abs=1e-9)


def test_clamp_leaves_inside_targets_untouched() -> None:
    target = Target(position=field_point(0.2, 0.05), heading=0.3, source=Mode.SHADOW)
    assert get_field_model().clamp(target) is target


def test_outside_by_and_defense_zone() -> None:
    zone = get_field_model()
    assert zone.outside_by(field_point(0.2, 0.0)) < 0
    assert zone.outside_by(field_point(0.02, 0.0)) > 0
    assert zone.outside_by(field_point(0.2, 0.3)) > 0
    assert zone.in_defense_zone(field_point(0.3, 0.4))
    assert not zone.in_defense_zone(field_point(0.6, 0.0))
    assert not zone.in_defense_zone(field_point(-0.05, 0.0))


def test_clamp_point_inset() -> None:
    zone = get_field_model()
    p = zone.clamp_point(field_point(0.0, 0.0), inset=0.02)
    assert zone.outside_by(p) == pytest.approx(-0.02)
