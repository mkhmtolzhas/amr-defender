"""Control loop pieces that need no ROS: the per-tick callback, stop flag and stop burst.

Kept free of rclpy so the safety behaviour (stop on a failing tick, stop burst on exit) is
tested without ROS (tasks T031).
"""

import logging
import signal
import threading
import time
from collections.abc import Callable, Generator
from contextlib import contextmanager

from defender.entities.decision import WheelCommand
from defender.gateways.command_sink import CommandSink
from defender.gateways.telemetry import TelemetrySink
from defender.usecase.defend import DefendUseCase

log = logging.getLogger(__name__)

OVERRUN_FACTOR = 1.5
RATE_REPORT_S = 10.0
STOP_GAP_S = 0.02


class ControlLoop:
    """One timer callback per tick. A failing tick stops the wheels; the node keeps going."""

    def __init__(
        self,
        *,
        usecase: DefendUseCase,
        sink: CommandSink,
        telemetry: TelemetrySink,
        clock: Callable[[], float],
        rate_hz: float,
    ) -> None:
        self._usecase = usecase
        self._sink = sink
        self._telemetry = telemetry
        self._clock = clock
        self._period = 1.0 / rate_hz
        self._last_tick: float | None = None
        self._window_start: float | None = None
        self._window_ticks = 0

    def tick(self) -> None:
        now = self._clock()
        self._watch_rate(now)
        try:
            decision, snapshot = self._usecase.step(now)
        except Exception:
            log.exception("control tick failed, stopping wheels")
            self._sink.send(self._usecase.emergency_stop())
            return
        self._sink.send(decision.wheels)
        self._telemetry.emit(decision, snapshot)

    def _watch_rate(self, now: float) -> None:
        if self._last_tick is not None and now - self._last_tick > OVERRUN_FACTOR * self._period:
            log.warning(
                "tick_overrun",
                extra={"period_s": round(now - self._last_tick, 4), "expected_s": self._period},
            )
        self._last_tick = now
        if self._window_start is None:
            self._window_start = now
        self._window_ticks += 1
        elapsed = now - self._window_start
        if elapsed >= RATE_REPORT_S:
            log.info("loop rate", extra={"hz": round(self._window_ticks / elapsed, 2)})
            self._window_start, self._window_ticks = now, 0


@contextmanager
def stop_flag() -> Generator[threading.Event]:
    flag = threading.Event()
    previous = {
        sig: signal.signal(sig, lambda *_: flag.set()) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        yield flag
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def send_stop(sink: CommandSink, usecase_stop: WheelCommand, repeats: int) -> None:
    for _ in range(repeats):
        sink.send(usecase_stop)
        time.sleep(STOP_GAP_S)
