import math

import pytest

from defender.core.config import get_config
from defender.entities.decision import BodyTwist
from defender.services.mecanum import get_wheel_mixer


def settle(twist: BodyTwist):
    mixer = get_wheel_mixer()
    command = mixer.mix(twist)
    for _ in range(10):
        command = mixer.mix(twist)
    return command


def test_forward_all_positive() -> None:
    c = settle(BodyTwist(vx=0.3, vy=0.0, omega=0.0))
    assert min(c.fl, c.fr, c.rl, c.rr) > 0


def test_left_strafe_signs() -> None:
    c = settle(BodyTwist(vx=0.0, vy=0.2, omega=0.0))
    assert c.fl < 0 and c.rr < 0 and c.fr > 0 and c.rl > 0


def test_counter_clockwise_rotation_signs() -> None:
    c = settle(BodyTwist(vx=0.0, vy=0.0, omega=2.0))
    assert c.fl < 0 and c.rl < 0 and c.fr > 0 and c.rr > 0


def test_saturation_keeps_proportions() -> None:
    w = get_config().wheels
    c = settle(BodyTwist(vx=2.0, vy=1.0, omega=0.0))
    assert max(abs(c.fl), abs(c.fr), abs(c.rl), abs(c.rr)) == w.pwm_max
    small = (abs(c.fl) - w.deadzone) / (w.pwm_max - w.deadzone)
    assert small == pytest.approx(1 / 3, abs=0.02)


def test_no_pwm_inside_dead_zone_while_ramping_from_rest() -> None:
    w = get_config().wheels
    mixer = get_wheel_mixer()
    for twist in [BodyTwist(vx=0.4, vy=0.1, omega=1.0)] * 8 + [
        BodyTwist(vx=0.0, vy=0.0, omega=0.0)
    ] * 8:
        c = mixer.mix(twist)
        for value in (c.fl, c.fr, c.rl, c.rr):
            assert value == 0 or w.deadzone <= abs(value) <= w.pwm_max


def test_slew_limits_normalised_step() -> None:
    w = get_config().wheels
    c = get_wheel_mixer().mix(BodyTwist(vx=10.0, vy=0.0, omega=0.0))
    expected = math.ceil(w.deadzone + w.slew_per_tick * (w.pwm_max - w.deadzone))
    assert c.fl == expected


def test_stop_is_immediate_and_inversion_applies(configure) -> None:
    configure({"wheels": {"fl": {"invert": True, "trim": 1.0}}})
    mixer = get_wheel_mixer()
    settle_cmd = None
    for _ in range(10):
        settle_cmd = mixer.mix(BodyTwist(vx=0.3, vy=0.0, omega=0.0))
    assert settle_cmd is not None and settle_cmd.fl < 0 < settle_cmd.fr
    assert mixer.stop().is_stop()
    assert mixer.wire((1, 1, 1, 1), 150).fl == -150


def test_measured_full_speed_and_turn_lever_set_the_pwm_scale(configure) -> None:
    configure({"wheels": {"v_full": 1.0, "turn_k": 0.2, "deadzone": 75}})
    half = settle(BodyTwist(vx=0.5, vy=0.0, omega=0.0))
    assert half.fl == math.ceil(75 + 0.5 * (255 - 75))
    turn = settle(BodyTwist(vx=0.0, vy=0.0, omega=2.5))
    assert turn.fr == half.fr and turn.fl == -half.fl


@pytest.mark.parametrize(
    "twist",
    [
        BodyTwist(vx=0.2, vy=0.0, omega=0.0),
        BodyTwist(vx=0.0, vy=-0.15, omega=0.0),
        BodyTwist(vx=0.1, vy=0.05, omega=-1.5),
    ],
)
def test_twist_of_inverts_the_settled_mix(configure, twist: BodyTwist) -> None:
    configure({"wheels": {"fl": {"invert": True}, "rr": {"trim": 0.9}}})
    back = get_wheel_mixer().twist_of(settle(twist))
    assert back.vx == pytest.approx(twist.vx, abs=0.01)
    assert back.vy == pytest.approx(twist.vy, abs=0.01)
    assert back.omega == pytest.approx(twist.omega, abs=0.1)
