"""SC-005 budget: one decision costs a small part of the 33 ms period."""

import statistics
import time

from sim import Sim, field_point, goal_point, shadow_pose


def test_tick_is_cheap() -> None:
    start = field_point(0.8, 0.2)
    sim = Sim(robot=shadow_pose(start), ball=start, noise=0.004)
    sim.kick((goal_point(0.2) - start).unit() * 0.6)
    costs = []
    for _ in range(600):
        t0 = time.perf_counter()
        sim.step()
        costs.append(time.perf_counter() - t0)
    costs.sort()
    assert statistics.mean(costs) < 0.002
    assert costs[int(len(costs) * 0.99)] < 0.010
