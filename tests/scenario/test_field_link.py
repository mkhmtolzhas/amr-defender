"""Play on the field link (research R19): late, irregular vision and a lagging chassis.

The same seeds are played twice, without and with the delay compensation: compensation must keep
the robot on the arc instead of overshooting and recovering again and again.
"""

import itertools
import random
from dataclasses import dataclass

from conftest import Configure
from sim import FieldLink, Sim, field_point, goal_point, shadow_pose

from defender.core.config import get_config
from defender.entities.decision import Mode

SEEDS = range(4)


@dataclass
class Play:
    goals: int = 0
    recover: int = 0
    recover_again: int = 0
    return_inside: int = 0


def play(configure: Configure, vision_delay: float, actuation_delay: float) -> Play:
    base = get_config()
    overrides = {
        "motion": {"drive": base.motion.drive},
        "arc": {"r_min": base.arc.r_min, "r_max": base.arc.r_max},
        "modes": {"clear": {"enabled": base.modes.clear.enabled}},
        "tracking": {"vision_delay_s": vision_delay, "actuation_delay_s": actuation_delay},
    }
    total = Play()
    for seed in SEEDS:
        configure(overrides)
        rng = random.Random(seed)
        start = field_point(0.8, rng.uniform(-0.2, 0.2))
        sim = Sim(robot=shadow_pose(start), ball=start, noise=0.003, seed=seed, link=FieldLink())
        for _ in range(6):
            sim.ball = field_point(rng.uniform(0.35, 1.1), rng.uniform(-0.4, 0.4))
            wide = rng.random() >= 0.6
            aim = (
                field_point(1.2, rng.uniform(-0.4, 0.4))
                if wide
                else goal_point(rng.uniform(-1.4, 1.4))
            )
            sim.kick((aim - sim.ball).unit() * rng.uniform(0.0, 0.7))
            sim.run(5.0)
        episodes = [m for m, _ in itertools.groupby(sim.result.modes())]
        total.goals += len(sim.result.goals)
        total.recover += episodes.count(Mode.RECOVER.value)
        total.return_inside += episodes.count(Mode.RETURN_INSIDE.value)
        total.recover_again += sum(
            1
            for a, b, c in zip(episodes, episodes[1:], episodes[2:], strict=False)
            if a == c == Mode.RECOVER.value and b == Mode.SHADOW.value
        )
    return total


def test_delay_compensation_stops_the_overshoot(configure: Configure) -> None:
    link = FieldLink()
    late = play(configure, 0.0, 0.0)
    compensated = play(configure, link.vision_delay + link.network_jitter, 0.06)
    assert compensated.goals <= late.goals
    assert compensated.recover <= late.recover * 0.6
    assert compensated.recover_again <= max(2, late.recover_again // 2)
    assert compensated.return_inside <= 2
