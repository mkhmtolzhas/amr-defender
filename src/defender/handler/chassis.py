"""`defender chassis-test`: hold one wheel pattern for a while, then stop (FR-029b)."""

import logging
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from defender.gateways.command_sink import get_command_sink
from defender.handler.loop import send_stop, stop_flag
from defender.usecase.chassis_test import get_chassis_test_usecase

log = logging.getLogger(__name__)


def run_pattern(
    *, pattern: str, pwm: int, duration: float, rate_hz: float, stop_repeats: int
) -> int:
    usecase = get_chassis_test_usecase()
    command = usecase.command(pattern, pwm)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("defender_chassis_test")
    sink = get_command_sink(node)
    with stop_flag() as stop:
        try:
            log.info(
                "chassis test", extra={"pattern": pattern, "pwm": pwm, "command": str(command)}
            )
            end = time.monotonic() + duration
            while time.monotonic() < end and not stop.is_set():
                sink.send(command)
                time.sleep(1.0 / rate_hz)
        finally:
            send_stop(sink, usecase.stop(), stop_repeats)
            sink.close()
            node.destroy_node()
            rclpy.try_shutdown()
    return 0
