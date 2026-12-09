import math
import random

import pytest
from sim import Sim, field_point, goal_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import Mode
from defender.entities.geometry import v2

FRONT = math.radians(30)
# The tank reaches the crossing point nose-on and turns back while the ball arrives: every shot
# is blocked, but 6-10 of 20 hit its side (research R18).
FRONT_SHOTS = {"holonomic": 18, "strafe": 18, "tank": 8}


def shot(
    start, aim: float, speed: float, settle: float = 1.0, seed: int = 0, noise: float = 0.0
) -> Sim:
    sim = Sim(robot=shadow_pose(start), ball=start, seed=seed, noise=noise)
    sim.run(settle)
    sim.kick((goal_point(aim) - start).unit() * speed)
    sim.run(3.0, until=lambda s: bool(s.result.contacts or s.result.goals))
    return sim


@pytest.mark.parametrize("noise", [0.0, 0.005])
def test_twenty_straight_shots_reach_the_front(noise: float) -> None:
    rng = random.Random(7)
    blocked = front = 0
    for i in range(20):
        start = field_point(rng.uniform(0.55, 0.9), rng.uniform(-0.3, 0.3))
        aim, speed = rng.uniform(-0.9, 0.9), rng.uniform(0.3, 1.0)
        sim = shot(start, aim=aim, speed=speed, seed=i, noise=noise)
        contacts = sim.result.contacts
        if contacts and not sim.result.goals:
            blocked += 1
            front += abs(contacts[0].bearing) <= FRONT
    assert blocked >= 18
    assert front >= FRONT_SHOTS[get_config().motion.drive]


def test_fast_shot_enters_intercept() -> None:
    sim = shot(field_point(0.8, 0.25), aim=-0.6, speed=0.8)
    assert Mode.INTERCEPT.value in sim.result.modes()
    assert any(d.reason == "ball_fast_on_goal" for d in sim.result.decisions)


def test_wide_shot_does_not_trigger_intercept() -> None:
    c = get_config()
    start = field_point(0.8, 0.1)
    sim = Sim(robot=shadow_pose(start), ball=start)
    sim.run(1.0)
    wide = v2(
        c.field.own_goal_side * c.field.length / 2,
        -(c.field.goal_width / 2 + c.field.post_margin + 0.12),
    )
    sim.kick((wide - start).unit() * 0.8)
    sim.run(1.0)
    assert Mode.INTERCEPT.value not in sim.result.modes()


def test_unreachable_intercept_only_turns() -> None:
    start = field_point(0.45, -0.25)
    sim = Sim(robot=shadow_pose(field_point(0.8, 0.3)), ball=start)
    sim.kick((goal_point(0.9) - start).unit() * 1.6)
    sim.run(0.4)
    held = [d.target for d in sim.result.decisions if d.mode is Mode.INTERCEPT and d.target]
    assert held and any(t.hold_position for t in held)


def test_ball_stops_intercept_ends_without_flapping() -> None:
    c = get_config()
    start = field_point(0.85, 0.0)
    sim = shot(start, aim=0.0, speed=0.6)
    sim.kick(v2(0.0, 0.0))
    sim.run(2.0)
    modes = sim.result.modes()
    assert modes[-1] != Mode.INTERCEPT.value
    changes = [i for i in range(1, len(modes)) if modes[i] != modes[i - 1]]
    dwell_ticks = c.modes.min_dwell_s * c.loop.rate_hz
    for a, b in zip(changes, changes[2:], strict=False):
        if modes[a - 1] == modes[b]:
            assert b - a >= dwell_ticks - 1


def test_noisy_still_ball_never_intercepts() -> None:
    start = field_point(0.6, 0.1)
    sim = Sim(robot=shadow_pose(start), ball=start, noise=0.006, seed=3)
    sim.run(5.0)
    assert Mode.INTERCEPT.value not in sim.result.modes()
