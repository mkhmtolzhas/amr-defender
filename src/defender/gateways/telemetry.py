"""Decision log (contracts/decision-log.md): JSON log lines, ROS topics and a JSONL file.

Key order is fixed and floats are rounded to 4 digits, so two replays of one bag produce
byte-identical files (SC-007).
"""

import json
import logging
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any

from defender.core.config import factory, get_config
from defender.entities.decision import Decision
from defender.entities.world import TrackedObject, WorldSnapshot

log = logging.getLogger("defender.decision")


def _r(value: float) -> float:
    return round(value, 4) + 0.0


def _object(obj: TrackedObject | None, now: float, *, theta: bool, velocity: bool) -> Any:
    if obj is None:
        return None
    out: dict[str, float] = {"x": _r(obj.position.x), "y": _r(obj.position.y)}
    if theta:
        out["theta"] = _r(obj.pose.theta)
    if velocity:
        out["vx"] = _r(obj.velocity.x)
        out["vy"] = _r(obj.velocity.y)
    out["age"] = _r(obj.age(now))
    return out


def decision_record(decision: Decision, snapshot: WorldSnapshot) -> dict[str, Any]:
    target = decision.target
    now = snapshot.now
    return {
        "t": _r(decision.t),
        "mode": decision.mode.value,
        "phase": decision.clear_phase.value if decision.clear_phase else None,
        "reason": decision.reason,
        "transition": decision.transition,
        "target": None
        if target is None
        else {
            "x": _r(target.position.x),
            "y": _r(target.position.y),
            "heading": _r(target.heading),
            "follow_arc": target.follow_arc,
            "hold": target.hold_position,
        },
        "robot": _object(snapshot.robot, now, theta=True, velocity=False),
        "ball": _object(snapshot.ball, now, theta=False, velocity=True),
        "hitter": _object(snapshot.hitter, now, theta=True, velocity=False),
        "twist": {
            "vx": _r(decision.twist.vx),
            "vy": _r(decision.twist.vy),
            "omega": _r(decision.twist.omega),
        },
        "wheels": {
            "fl": decision.wheels.fl,
            "fr": decision.wheels.fr,
            "rl": decision.wheels.rl,
            "rr": decision.wheels.rr,
        },
    }


def serialize(decision: Decision, snapshot: WorldSnapshot) -> str:
    return json.dumps(decision_record(decision, snapshot), ensure_ascii=False)


class TelemetrySink(ABC):
    @abstractmethod
    def emit(self, decision: Decision, snapshot: WorldSnapshot) -> None:
        """Record one tick."""
        raise NotImplementedError()

    @abstractmethod
    def close(self) -> None:
        """Flush and release resources."""
        raise NotImplementedError()


class JsonLogTelemetry(TelemetrySink):
    """Transitions always at INFO; otherwise a status line at most `status_hz` times a second."""

    def __init__(self, *, status_hz: float) -> None:
        self._period = 1.0 / status_hz
        self._last_status: float | None = None

    def emit(self, decision: Decision, snapshot: WorldSnapshot) -> None:
        due = self._last_status is None or decision.t - self._last_status >= self._period
        if not (decision.transition or due):
            return
        self._last_status = decision.t
        message = "mode change" if decision.transition else "status"
        log.info(message, extra={"decision": decision_record(decision, snapshot)})

    def close(self) -> None:
        return None


class JsonlTelemetry(TelemetrySink):
    def __init__(self, *, path: Path) -> None:
        self._file = path.open("w", encoding="utf-8")

    def emit(self, decision: Decision, snapshot: WorldSnapshot) -> None:
        self._file.write(serialize(decision, snapshot) + "\n")

    def close(self) -> None:
        self._file.close()


class MultiTelemetry(TelemetrySink):
    def __init__(self, sinks: list[TelemetrySink]) -> None:
        self._sinks = sinks

    def emit(self, decision: Decision, snapshot: WorldSnapshot) -> None:
        for sink in self._sinks:
            sink.emit(decision, snapshot)

    def close(self) -> None:
        for sink in self._sinks:
            sink.close()


@factory
def get_telemetry(node: Any) -> TelemetrySink:
    """Live telemetry; `node` (owned by the handler) is used only for the optional ROS topics."""
    c = get_config()
    sinks: list[TelemetrySink] = [JsonLogTelemetry(status_hz=c.log.status_hz)]
    if node is not None and (c.telemetry.publish_state or c.telemetry.publish_target):
        from defender.gateways.ros_telemetry import RosTelemetry

        sinks.append(
            RosTelemetry(
                node=node,
                publish_state=c.telemetry.publish_state,
                publish_target=c.telemetry.publish_target,
                prefix=c.ros.telemetry_prefix,
            )
        )
    return MultiTelemetry(sinks)


def open_file_telemetry(path: Path) -> TelemetrySink:
    """Not cached: every replay writes its own file."""
    return JsonlTelemetry(path=path)
