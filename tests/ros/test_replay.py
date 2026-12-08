"""Offline replay over a real rosbag2 file is deterministic (FR-028, SC-006)."""

import math
from pathlib import Path

import pytest

pytestmark = pytest.mark.ros

rosbag2_py = pytest.importorskip("rosbag2_py")


def write_bag(path: Path) -> None:
    from geometry_msgs.msg import Pose2D
    from rclpy.serialization import serialize_message

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    topics = ["/vision/ball/pose", "/vision/defender/pose", "/vision/hitter/pose"]
    for i, name in enumerate(topics):
        writer.create_topic(rosbag2_py.TopicMetadata(i, name, "geometry_msgs/msg/Pose2D", "cdr"))
    t0 = 1_765_000_000_000_000_000
    for k in range(120):
        t = k / 27
        ns = t0 + int(t * 1e9)
        writer.write(
            topics[0],
            serialize_message(Pose2D(x=-0.1 - 0.3 * t, y=0.1 * math.sin(t), theta=0.0)),
            ns,
        )
        writer.write(topics[1], serialize_message(Pose2D(x=-0.6, y=0.02, theta=0.1)), ns + 1000)
        if k % 3 == 0:
            writer.write(
                topics[2], serialize_message(Pose2D(x=0.3, y=0.2, theta=math.pi)), ns + 2000
            )
    del writer


def test_replay_twice_gives_identical_logs(tmp_path: Path) -> None:
    from defender.handler.replay import replay

    bag = tmp_path / "bag"
    write_bag(bag)
    first, second = tmp_path / "a.jsonl", tmp_path / "b.jsonl"
    summary = replay(bag=bag, out=first, rate_hz=30.0)
    replay(bag=bag, out=second, rate_hz=30.0)
    assert summary.ticks > 100
    assert summary.messages == 120 * 2 + 40
    assert summary.outside_ticks == 0
    assert first.read_bytes() == second.read_bytes()
    assert set(summary.modes) - {"STOP"}
