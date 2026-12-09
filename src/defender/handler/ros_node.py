"""The live ROS 2 node: vision in, 30 Hz control loop, wheel commands and telemetry out.

rclpy is initialised without its own signal handlers: SIGINT/SIGTERM only set a flag, so the
context is still alive when the stop command is published in `finally` (constitution V, VI).
"""

import logging
from collections.abc import Callable
from typing import Any

import rclpy
from geometry_msgs.msg import Pose2D
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from defender.entities.world import ObjectKind
from defender.gateways.command_sink import CommandSink, get_command_sink, get_null_command_sink
from defender.gateways.telemetry import TelemetrySink, get_telemetry
from defender.handler.loop import ControlLoop, send_stop, stop_flag
from defender.usecase.defend import DefendUseCase, get_defend_usecase

log = logging.getLogger(__name__)


def vision_topics(robot_pose_topic: str) -> dict[str, ObjectKind]:
    """Vision topics by object; the robot's own pose topic is `ros.robot_pose_topic`."""
    return {
        "/vision/ball/pose": ObjectKind.BALL,
        robot_pose_topic: ObjectKind.ROBOT,
        "/vision/hitter/pose": ObjectKind.HITTER,
    }


def node_clock(node: Any) -> Callable[[], float]:
    return lambda: node.get_clock().now().nanoseconds * 1e-9


def subscribe_vision(
    node: Any, usecase: DefendUseCase, clock: Callable[[], float], robot_pose_topic: str
) -> None:
    for topic, kind in vision_topics(robot_pose_topic).items():

        def on_pose(msg: Pose2D, kind: ObjectKind = kind) -> None:
            usecase.observe(kind, msg.x, msg.y, msg.theta, clock())

        node.create_subscription(Pose2D, topic, on_pose, qos_profile_sensor_data)


def run(
    *,
    rate_hz: float,
    stop_repeats: int,
    dry_run: bool,
    node_name: str = "defender",
    robot_pose_topic: str = "/vision/defender/pose",
) -> int:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(node_name)
    sink: CommandSink | None = None
    telemetry: TelemetrySink | None = None
    usecase = get_defend_usecase()
    with stop_flag() as stop:
        try:
            sink = get_null_command_sink() if dry_run else get_command_sink(node)
            telemetry = get_telemetry(node)
            clock = node_clock(node)
            loop = ControlLoop(
                usecase=usecase, sink=sink, telemetry=telemetry, clock=clock, rate_hz=rate_hz
            )
            subscribe_vision(node, usecase, clock, robot_pose_topic)
            node.create_timer(1.0 / rate_hz, loop.tick)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            log.info("defender running", extra={"rate_hz": rate_hz, "dry_run": dry_run})
            sink.send(usecase.emergency_stop())
            while not stop.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
            log.info("shutdown requested, stopping wheels")
        finally:
            if sink is not None:
                send_stop(sink, usecase.emergency_stop(), stop_repeats)
                sink.close()
            if telemetry is not None:
                telemetry.close()
            node.destroy_node()
            rclpy.try_shutdown()
    return 0
