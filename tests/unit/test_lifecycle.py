from defender.core.config import get_config
from defender.entities.decision import WheelCommand
from defender.entities.world import ObjectKind
from defender.gateways.command_sink import CommandSink
from defender.gateways.telemetry import TelemetrySink
from defender.handler.loop import ControlLoop, send_stop
from defender.usecase.defend import get_defend_usecase


class RecordingSink(CommandSink):
    def __init__(self) -> None:
        self.sent: list[WheelCommand] = []

    def send(self, command: WheelCommand) -> None:
        self.sent.append(command)

    def close(self) -> None:
        return None


class NoTelemetry(TelemetrySink):
    def emit(self, decision, snapshot) -> None:
        return None

    def close(self) -> None:
        return None


def test_failing_tick_sends_stop_and_loop_survives(monkeypatch) -> None:
    usecase = get_defend_usecase()
    sink = RecordingSink()
    clock = iter([0.0, 1 / 30, 2 / 30])
    loop = ControlLoop(
        usecase=usecase, sink=sink, telemetry=NoTelemetry(), clock=lambda: next(clock), rate_hz=30
    )

    def boom(now: float):
        raise RuntimeError("tick failed")

    monkeypatch.setattr(usecase, "step", boom)
    loop.tick()
    loop.tick()
    assert sink.sent == [WheelCommand.STOP, WheelCommand.STOP]


def test_heartbeat_zero_command_every_tick_without_pose() -> None:
    usecase = get_defend_usecase()
    sink = RecordingSink()
    times = iter(i / 30 for i in range(5))
    loop = ControlLoop(
        usecase=usecase, sink=sink, telemetry=NoTelemetry(), clock=lambda: next(times), rate_hz=30
    )
    usecase.observe(ObjectKind.BALL, 0.0, 0.0, 0.0, 0.0)
    for _ in range(5):
        loop.tick()
    assert sink.sent == [WheelCommand.STOP] * 5


def test_stop_burst_repeats() -> None:
    sink = RecordingSink()
    send_stop(sink, WheelCommand.STOP, get_config().output.stop_repeats)
    assert sink.sent == [WheelCommand.STOP] * get_config().output.stop_repeats
