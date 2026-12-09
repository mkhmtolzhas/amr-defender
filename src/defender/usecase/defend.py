"""One control tick: snapshot → mode → target → twist → wheel PWM (plan.md, «Внутри tick»)."""

from dataclasses import replace

from defender.core.config import factory, get_config
from defender.entities.decision import ZERO_TWIST, Decision, Mode, ModeState, WheelCommand
from defender.entities.field import Arc
from defender.entities.geometry import Vec2
from defender.entities.world import ObjectKind, WorldSnapshot
from defender.services.arc import ArcModel, get_arc_model
from defender.services.behaviors import Behaviors, get_behaviors
from defender.services.field_model import FieldModel, get_field_model
from defender.services.mecanum import WheelMixer, get_wheel_mixer
from defender.services.mode_selector import ModeSelector, get_mode_selector
from defender.services.motion import MotionController, get_motion_controller
from defender.services.motion_history import (
    WHEEL_WATCHDOG_S,
    MotionHistory,
    get_motion_history,
)
from defender.services.tracker import Tracker, get_tracker


class DefendUseCase:
    """Stateful across ticks: the mode state and the smoothed arc radius live here."""

    def __init__(
        self,
        *,
        tracker: Tracker,
        selector: ModeSelector,
        behaviors: Behaviors,
        field_model: FieldModel,
        arc_model: ArcModel,
        motion: MotionController,
        mixer: WheelMixer,
        dt: float,
        history: MotionHistory | None = None,
    ) -> None:
        self._tracker = tracker
        self._selector = selector
        self._behaviors = behaviors
        self._zone = field_model
        self._arc_model = arc_model
        self._motion = motion
        self._mixer = mixer
        self._dt = dt
        self._history = history
        self._last_tick: float | None = None
        self._state: ModeState | None = None
        self._arc: Arc = arc_model.initial()

    @property
    def arc(self) -> Arc:
        return self._arc

    def observe(self, kind: ObjectKind, x: float, y: float, theta: float, stamp: float) -> None:
        """One vision frame; for the robot x/y is the blue disc, theta points at the green one."""
        self._tracker.update_pose(kind, x, y, theta, stamp)

    def step(self, now: float) -> tuple[Decision, WorldSnapshot]:
        snapshot = self._tracker.snapshot(now)
        return self.tick(snapshot), snapshot

    def outside_by(self, point: Vec2) -> float:
        return self._zone.outside_by(point)

    def _elapsed(self, now: float) -> float:
        """Real time since the previous tick: a loaded laptop ticks late (R20)."""
        last, self._last_tick = self._last_tick, now
        if last is None or now <= last:
            return self._dt
        if now - last >= WHEEL_WATCHDOG_S:
            # The ESP32 has stopped the wheels by now: ramp up from rest, as after a stop.
            self._motion.reset()
            self._mixer.stop()
            return self._dt
        return now - last

    def tick(self, snapshot: WorldSnapshot) -> Decision:
        dt = self._elapsed(snapshot.now)
        previous = self._state
        frozen = previous is not None and previous.mode is Mode.INTERCEPT
        ball = snapshot.ball.position if snapshot.ball is not None else None
        self._arc = self._arc_model.update(self._arc, ball, frozen=frozen)
        state = self._selector.select(snapshot, previous, self._arc)
        transition = previous is None or previous.mode is not state.mode
        target = self._behaviors.target_for(snapshot, state, self._arc)
        if target is None or snapshot.robot is None:
            target = None
            twist = ZERO_TWIST
            wheels = self.emergency_stop()
        else:
            target = self._zone.clamp(target)
            twist = self._motion.command(snapshot.robot, target, self._arc, dt)
            wheels = self._mixer.mix(twist, dt / self._dt)
        if self._history is not None:
            self._history.record(snapshot.now, self._mixer.twist_of(wheels))
        self._state = replace(state, last_target=target)
        return Decision(
            t=snapshot.now,
            mode=state.mode,
            clear_phase=state.clear_phase,
            reason=state.reason,
            target=target,
            twist=twist,
            wheels=wheels,
            transition=transition,
        )

    def emergency_stop(self) -> WheelCommand:
        self._motion.reset()
        return self._mixer.stop()


@factory
def get_defend_usecase() -> DefendUseCase:
    return DefendUseCase(
        tracker=get_tracker(),
        selector=get_mode_selector(),
        behaviors=get_behaviors(),
        field_model=get_field_model(),
        arc_model=get_arc_model(),
        motion=get_motion_controller(),
        mixer=get_wheel_mixer(),
        dt=1.0 / get_config().loop.rate_hz,
        history=get_motion_history(),
    )
