"""Offline run of the decision core over a recorded bag (FR-032, research R12).

Messages are fed with their recorded receive time (relative to the first message) and every
control tick that falls due before a message is run first, so the core sees exactly the order
the live node would have seen. Wheels go nowhere; decisions go to a JSONL file.
"""

import logging
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from defender.core.config import reset_factories
from defender.gateways.telemetry import TelemetrySink, open_file_telemetry
from defender.handler.ros_node import vision_topics
from defender.usecase.defend import DefendUseCase, get_defend_usecase

log = logging.getLogger(__name__)


@dataclass
class ReplaySummary:
    ticks: int = 0
    messages: int = 0
    modes: Counter[str] = field(default_factory=Counter)
    outside_ticks: int = 0


def _open(bag: Path) -> rosbag2_py.SequentialReader:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag)),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    return reader


def _tick(usecase: DefendUseCase, sink: TelemetrySink, now: float, summary: ReplaySummary) -> None:
    decision, snapshot = usecase.step(now)
    sink.emit(decision, snapshot)
    summary.ticks += 1
    summary.modes[decision.mode.value] += 1
    if snapshot.robot is not None and usecase.outside_by(snapshot.robot.position) > 0.0:
        summary.outside_ticks += 1


def replay(
    *, bag: Path, out: Path, rate_hz: float, robot_pose_topic: str = "/vision/defender/pose"
) -> ReplaySummary:
    topics_by_name = vision_topics(robot_pose_topic)
    reset_factories()
    usecase = get_defend_usecase()
    sink = open_file_telemetry(out)
    reader = _open(bag)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [name for name in topics_by_name if name in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    summary = ReplaySummary()
    dt = 1.0 / rate_hz
    start: int | None = None
    tick_index = 0
    try:
        while reader.has_next():
            topic, data, stamp_ns = reader.read_next()
            if start is None:
                start = stamp_ns
            now = (stamp_ns - start) * 1e-9
            while tick_index * dt <= now:
                _tick(usecase, sink, tick_index * dt, summary)
                tick_index += 1
            msg = deserialize_message(data, get_message(types[topic]))
            usecase.observe(topics_by_name[topic], msg.x, msg.y, msg.theta, now)
            summary.messages += 1
    finally:
        sink.close()
    log.info(
        "replay done",
        extra={
            "bag": str(bag),
            "out": str(out),
            "ticks": summary.ticks,
            "messages": summary.messages,
            "modes": dict(sorted(summary.modes.items())),
            "outside_ticks": summary.outside_ticks,
        },
    )
    return summary
