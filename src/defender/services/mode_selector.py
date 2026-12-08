"""Mode selection with priorities, hysteresis and dwell (FR-006, FR-007; data-model `Mode`).

Every tick each mode is checked in priority order. For the current mode the test is its *stay*
condition, for the others their *entry* condition; the first mode that passes wins. A more
important mode in `ENTER_NOW` preempts at once, others wait for `min_dwell_s` of the current
mode. A current mode whose stay condition failed is left at once if it is in `LEAVE_NOW`, else
after its dwell. CLEAR sits before SHADOW in the order because SHADOW is the fallback that is
always active; it still yields to everything else.
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, replace

from defender.core.config import factory, get_config
from defender.entities.decision import ClearPhase, Mode, ModeState
from defender.entities.field import Arc, FieldGeometry
from defender.entities.world import TrackedObject, WorldSnapshot
from defender.services.arc import ArcModel, get_arc_model
from defender.services.behaviors import ball_inside_arc, clear_plan, clear_standoff
from defender.services.field_model import FieldModel, field_geometry, get_field_model
from defender.services.geometry import angle_error
from defender.services.predictor import Predictor, get_predictor

ORDER = (
    Mode.STOP,
    Mode.HOME,
    Mode.RETURN_INSIDE,
    Mode.INTERCEPT,
    Mode.RECOVER,
    Mode.BLOCK_HITTER,
    Mode.CLEAR,
    Mode.SHADOW,
)
ENTER_NOW = frozenset({Mode.STOP, Mode.HOME, Mode.RETURN_INSIDE, Mode.INTERCEPT})
LEAVE_NOW = frozenset({Mode.STOP, Mode.HOME, Mode.RETURN_INSIDE, Mode.INTERCEPT, Mode.CLEAR})
ENTRY_REASON = {
    Mode.STOP: "pose_timeout",
    Mode.HOME: "ball_lost",
    Mode.RETURN_INSIDE: "outside_allowed_area",
    Mode.INTERCEPT: "ball_fast_on_goal",
    Mode.RECOVER: "off_arc",
    Mode.BLOCK_HITTER: "hitter_possession",
    Mode.CLEAR: "ball_slow_in_zone",
}
APPROACH_TOLERANCE = 0.03
APPROACH_HEADING_TOLERANCE = 0.3


class ModeSelector(ABC):
    @abstractmethod
    def select(self, snapshot: WorldSnapshot, state: ModeState | None, arc: Arc) -> ModeState:
        """Next mode state; `state` is None before the first tick."""
        raise NotImplementedError()


@dataclass(kw_only=True, frozen=True, slots=True)
class SelectorParams:
    min_dwell_s: float
    stop_release_s: float
    ball_reacquire_s: float
    inside_hysteresis: float
    post_margin: float
    v_enter: float
    v_exit: float
    post_margin_exit: float
    off_arc_enter: float
    off_arc_exit: float
    possession_enter: float
    possession_exit: float
    clear_enabled: bool
    clear_v_max: float
    clear_hitter_min: float
    clear_hitter_abort: float
    clear_allow_without_hitter: bool
    clear_arm_s: float
    clear_timeout_s: float
    clear_standoff: float
    push_distance: float


class PriorityModeSelector(ModeSelector):
    def __init__(
        self,
        *,
        field: FieldGeometry,
        field_model: FieldModel,
        arc_model: ArcModel,
        predictor: Predictor,
        params: SelectorParams,
    ) -> None:
        self._field = field
        self._zone = field_model
        self._arc = arc_model
        self._predictor = predictor
        self._p = params
        self._robot_since: float | None = None
        self._ball_since: float | None = None
        self._clear_since: float | None = None

    def select(self, snapshot: WorldSnapshot, state: ModeState | None, arc: Arc) -> ModeState:
        now = snapshot.now
        self._track_presence(snapshot)
        if state is None:
            state = ModeState(mode=Mode.STOP, entered_at=now, reason="startup")
        self._track_clear_condition(snapshot, arc)
        chosen = next(m for m in ORDER if self._active(m, m is state.mode, snapshot, state, arc))
        if chosen is state.mode:
            return self._advance(snapshot, state, arc)
        dwell_done = now - state.entered_at >= self._p.min_dwell_s
        more_important = ORDER.index(chosen) < ORDER.index(state.mode)
        current_alive = self._active(state.mode, True, snapshot, state, arc)
        if more_important:
            switch = chosen in ENTER_NOW or dwell_done
        else:
            switch = not current_alive and (state.mode in LEAVE_NOW or dwell_done)
        if not switch:
            return self._advance(snapshot, state, arc)
        return self._enter(chosen, snapshot, state)

    def _enter(self, mode: Mode, snapshot: WorldSnapshot, previous: ModeState) -> ModeState:
        reason = ENTRY_REASON.get(mode, f"{previous.mode.lower()}_done")
        if mode is Mode.STOP and previous.mode is Mode.STOP:
            reason = previous.reason
        return ModeState(
            mode=mode,
            entered_at=snapshot.now,
            reason=reason,
            clear_phase=ClearPhase.APPROACH if mode is Mode.CLEAR else None,
        )

    def _track_presence(self, snapshot: WorldSnapshot) -> None:
        now = snapshot.now
        if snapshot.robot is None:
            self._robot_since = None
        elif self._robot_since is None:
            self._robot_since = now
        if snapshot.ball is None:
            self._ball_since = None
        elif self._ball_since is None:
            self._ball_since = now

    def _track_clear_condition(self, snapshot: WorldSnapshot, arc: Arc) -> None:
        if self._clear_condition(snapshot, arc):
            if self._clear_since is None:
                self._clear_since = snapshot.now
        else:
            self._clear_since = None

    def _active(
        self, mode: Mode, current: bool, snap: WorldSnapshot, state: ModeState, arc: Arc
    ) -> bool:
        robot, ball, now = snap.robot, snap.ball, snap.now
        p = self._p
        if mode is Mode.STOP:
            if robot is None or self._robot_since is None:
                return True
            return current and now - self._robot_since < p.stop_release_s
        if robot is None:
            return False
        if mode is Mode.HOME:
            if ball is None or self._ball_since is None:
                return True
            return current and now - self._ball_since < p.ball_reacquire_s
        if mode is Mode.RETURN_INSIDE:
            outside = self._zone.outside_by(robot.position)
            return outside > 0.0 if current else outside > p.inside_hysteresis
        if ball is None:
            return mode is Mode.SHADOW
        match mode:
            case Mode.INTERCEPT:
                return self._shot(ball, current)
            case Mode.RECOVER:
                if state.mode is Mode.CLEAR and not current:
                    return False
                distance = self._arc.distance_from(arc, robot.position)
                return distance > (p.off_arc_exit if current else p.off_arc_enter)
            case Mode.BLOCK_HITTER:
                return self._hitter_threat(snap.hitter, ball, current)
            case Mode.CLEAR:
                return self._clear_alive(snap, state, arc) if current else self._clear_armed(now)
            case _:
                return True

    def _shot(self, ball: TrackedObject, current: bool) -> bool:
        p = self._p
        speed_ok = ball.speed() > (p.v_exit if current else p.v_enter)
        margin = p.post_margin_exit if current else p.post_margin
        return speed_ok and self._predictor.shot_on_goal(ball, margin) is not None

    def _hitter_threat(
        self, hitter: TrackedObject | None, ball: TrackedObject, current: bool
    ) -> bool:
        if hitter is None:
            return False
        p = self._p
        reach = p.possession_exit if current else p.possession_enter
        if (hitter.position - ball.position).norm() >= reach:
            return False
        margin = p.post_margin_exit if current else p.post_margin
        return self._predictor.kick_line_in_mouth(ball.position, hitter.pose.theta, margin)

    def _hitter_far(self, hitter: TrackedObject | None, ball: TrackedObject, limit: float) -> bool:
        if hitter is None:
            return self._p.clear_allow_without_hitter
        return (hitter.position - ball.position).norm() > limit

    def _clear_condition(self, snap: WorldSnapshot, arc: Arc) -> bool:
        p = self._p
        robot, ball = snap.robot, snap.ball
        if not p.clear_enabled or robot is None or ball is None:
            return False
        if not self._zone.in_defense_zone(ball.position) or ball.speed() >= p.clear_v_max:
            return False
        if not self._hitter_far(snap.hitter, ball, p.clear_hitter_min):
            return False
        if ball_inside_arc(arc, ball.position, self._field.robot_radius):
            return False
        plan = clear_plan(self._field, ball.position, p.clear_standoff)
        robot_goal_side = self._field.depth(robot.position) < self._field.depth(ball.position)
        return robot_goal_side and self._zone.outside_by(plan.approach_point) <= 0.0

    def _clear_armed(self, now: float) -> bool:
        return self._clear_since is not None and now - self._clear_since >= self._p.clear_arm_s

    def _clear_alive(self, snap: WorldSnapshot, state: ModeState, arc: Arc) -> bool:
        p = self._p
        robot, ball = snap.robot, snap.ball
        if robot is None or ball is None or snap.now - state.entered_at > p.clear_timeout_s:
            return False
        if not self._hitter_far(snap.hitter, ball, p.clear_hitter_abort):
            return False
        if state.clear_phase is ClearPhase.RETREAT:
            return self._arc.distance_from(arc, robot.position) > p.off_arc_exit
        if state.clear_phase is ClearPhase.PUSH:
            return True
        return self._zone.in_defense_zone(ball.position)

    def _advance(self, snap: WorldSnapshot, state: ModeState, arc: Arc) -> ModeState:
        """CLEAR sub-phases: line up behind the ball, push through it, back off to the arc."""
        robot, ball = snap.robot, snap.ball
        if state.mode is not Mode.CLEAR or robot is None or ball is None:
            return state
        p = self._p
        if state.clear_phase is ClearPhase.APPROACH:
            plan = clear_plan(self._field, ball.position, p.clear_standoff)
            lined_up = (robot.position - plan.approach_point).norm() <= APPROACH_TOLERANCE
            facing = (
                abs(angle_error(plan.push_direction.angle(), robot.pose.theta))
                <= APPROACH_HEADING_TOLERANCE
            )
            if lined_up and facing:
                return replace(state, clear_phase=ClearPhase.PUSH, clear_push_origin=robot.position)
        elif state.clear_phase is ClearPhase.PUSH:
            origin = state.clear_push_origin or robot.position
            pushed = (robot.position - origin).norm() >= p.push_distance * 0.9
            gone = not self._zone.in_defense_zone(ball.position) or ball.speed() > p.clear_v_max * 3
            if pushed or gone:
                return replace(state, clear_phase=ClearPhase.RETREAT)
        return state


@factory
def get_mode_selector() -> ModeSelector:
    c = get_config()
    m = c.modes
    return PriorityModeSelector(
        field=field_geometry(),
        field_model=get_field_model(),
        arc_model=get_arc_model(),
        predictor=get_predictor(),
        params=SelectorParams(
            min_dwell_s=m.min_dwell_s,
            stop_release_s=c.timeouts.stop_release_s,
            ball_reacquire_s=c.timeouts.ball_reacquire_s,
            inside_hysteresis=m.inside_hysteresis,
            post_margin=c.field.post_margin,
            v_enter=m.intercept.v_enter,
            v_exit=m.intercept.v_exit,
            post_margin_exit=m.intercept.post_margin_exit,
            off_arc_enter=m.recover.off_arc_enter,
            off_arc_exit=m.recover.off_arc_exit,
            possession_enter=m.hitter.possession_enter,
            possession_exit=m.hitter.possession_exit,
            clear_enabled=m.clear.enabled,
            clear_v_max=m.clear.v_max,
            clear_hitter_min=m.clear.hitter_min,
            clear_hitter_abort=m.clear.hitter_abort,
            clear_allow_without_hitter=m.clear.allow_without_hitter,
            clear_arm_s=m.clear.arm_s,
            clear_timeout_s=m.clear.timeout_s,
            clear_standoff=clear_standoff(c.robot.radius, m.shadow.ball_clearance),
            push_distance=m.clear.push_distance,
        ),
    )
