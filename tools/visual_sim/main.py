"""Interactive view of the Defender running on the scenario mini-simulator.

Every tick goes through the real `DefendUseCase` (tracker → mode → target → motion → wheels) and
the kinematic `tests/sim.py`, so what is drawn is exactly what the scenario tests check. Only the
window, the mouse and the keys are added here.

    uv run --with pygame-ce python tools/visual_sim/main.py
"""

import argparse
import itertools
import math
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

import pygame
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests"))
FIELD_CONFIG = ROOT / "config" / "defender.yaml"

from conftest import CHASSIS, merged  # noqa: E402
from sim import BALL_RADIUS, FieldLink, Sim, field_point, goal_point, shadow_pose  # noqa: E402

from defender.core.config import get_config, reset_factories, set_config_path  # noqa: E402
from defender.entities.decision import Decision, Mode  # noqa: E402
from defender.entities.geometry import ZERO, Pose, Vec2, heading_vector, v2  # noqa: E402
from defender.services.arc import get_arc_model  # noqa: E402
from defender.services.field_model import field_geometry, get_field_model  # noqa: E402
from defender.services.motion import get_motion_controller  # noqa: E402
from defender.services.predictor import get_predictor  # noqa: E402

WINDOW = (1380, 780)
SCALE = 540.0
FIELD_ORIGIN = (56, 70)
PANEL_X = 980
KICK_GAIN = 2.0
TIMELINE_TICKS = 300
TRAIL_TICKS = 120
SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 4.0)
DRIVES = ("strafe", "tank", "holonomic")
DRIVE_NAMES = {
    "strafe": "strafe · вбок + поворот",
    "tank": "танк · вперёд + поворот",
    "holonomic": "holonomic · 4 колеса",
}

BG = (24, 26, 30)
FIELD = (34, 92, 52)
LINE = (220, 226, 220)
TEXT = (230, 232, 236)
DIM = (150, 156, 166)
BALL = (255, 150, 30)
ROBOT = (70, 140, 255)
HITTER = (230, 70, 70)
TARGET = (255, 230, 80)

MODES: dict[Mode, tuple[tuple[int, int, int], str]] = {
    Mode.STOP: ((150, 150, 150), "нет свежей позы робота: колёса стоят"),
    Mode.HOME: ((120, 160, 200), "мяча не видно: центр дуги, лицом в поле"),
    Mode.RETURN_INSIDE: ((240, 80, 80), "робот вне разрешённой зоны: вернуться внутрь"),
    Mode.INTERCEPT: ((255, 150, 40), "мяч летит в ворота: встать на линию удара"),
    Mode.RECOVER: ((180, 110, 250), "робота сбили с дуги: вернуться на дугу"),
    Mode.BLOCK_HITTER: ((240, 90, 200), "соперник у мяча: закрыть линию его удара"),
    Mode.SHADOW: ((90, 210, 120), "на дуге между мячом и центром ворот, носом на мяч"),
    Mode.CLEAR: ((60, 210, 220), "медленный мяч в нашей зоне: выбить к борту"),
}

HELP = (
    "ЛКМ — мяч (тянуть = пнуть)    ПКМ — соперник    Shift+ПКМ — убрать",
    "Ctrl+ЛКМ — переставить робота    Пробел — пауза    → — шаг",
    "C — шасси    1..7 — сценарии    R — заново    +/- — скорость",
    "V — потерять робота    B — спрятать мяч    N — шум зрения    T — след",
    "L — связь: идеальная → как на поле → + компенсация    K — подвисания ноутбука",
)
LINKS = ("off", "late", "comp")
LINK_NAMES = {
    "late": "связь как на поле: 9,5 кадра/с, опоздание ~0,18 с",
    "comp": "связь как на поле + компенсация и predict",
}
STALL_RATE = 1.0  # K: the laptop stalls about once a second (0.05-1 s), as in the micro-ROS run
BAR_LABEL = 110  # px reserved for a bar's label
GHOST = (150, 150, 160)
BELIEF = (255, 170, 60)

SCENARIOS = (
    "1 тень: мяч стоит",
    "2 удар в ворота",
    "3 мяч катится вбок",
    "4 соперник у мяча",
    "5 робота сбили с дуги",
    "6 робот за линией ворот",
    "7 медленный мяч в зоне (CLEAR)",
)


class VisualSim(Sim):
    """`Sim` that also keeps the tracker snapshot, so the view can show what the robot believes."""

    view_robot_visible: bool = True
    view_ball_visible: bool = True
    drive: str = "holonomic"
    seen_robot: Pose | None = None

    def place_ball(self, position: Vec2, velocity: Vec2) -> None:
        self.ball, self.ball_velocity = position, velocity
        self._scored = False

    def set_noise(self, noise: float) -> None:
        self._noise = noise

    def _deliver(self) -> None:
        """Also keep the last robot frame vision delivered, to draw it next to the truth."""
        c = self.cfg.robot
        for frame in self._frames:
            if frame.arrival > self.t:
                break
            if frame.robot is not None:
                x, y, theta = frame.robot
                theta += c.heading_offset
                self.seen_robot = Pose(
                    position=v2(x, y) + heading_vector(theta) * c.body_offset, theta=theta
                )
        super()._deliver()


@dataclass
class View:
    chassis: str = "tank"
    paused: bool = False
    speed_index: int = 3
    robot_visible: bool = True
    ball_visible: bool = True
    noise: bool = False
    trail: bool = True
    scenario: int = 1
    link: str = "off"
    stalls: bool = False


def configure(chassis: str, link: str = "off") -> None:
    path = Path(tempfile.gettempdir()) / f"defender-visual-{chassis}-{link}.yaml"
    overrides = merged(CHASSIS[chassis])
    if (
        link == "comp"
    ):  # the field compensation, as config/defender.yaml sets it (research R19, R20)
        overrides["tracking"] = yaml.safe_load(FIELD_CONFIG.read_text("utf-8"))["tracking"]
    path.write_text(yaml.safe_dump(overrides), "utf-8")
    set_config_path(path)


def build(view: View) -> VisualSim:
    configure(view.chassis, view.link)
    reset_factories()
    robot, ball, velocity, hitter = scenario(view.scenario)
    sim = VisualSim(
        robot=robot,
        ball=ball,
        ball_velocity=velocity,
        hitter=hitter,
        noise=0.004 if view.noise else 0.0,
        robot_visible=lambda t: view.robot_visible,
        ball_visible=lambda t: view.ball_visible,
        link=None
        if view.link == "off"
        else FieldLink(stall_rate=STALL_RATE if view.stalls else 0.0),
    )
    sim.drive = view.chassis
    return sim


def scenario(n: int) -> tuple[Pose, Vec2, Vec2, Pose | None]:
    match n:
        case 2:
            ball = field_point(1.0, 0.25)
            return shadow_pose(ball), ball, (goal_point(-0.5) - ball).unit() * 0.8, None
        case 3:
            ball = field_point(0.8, -0.3)
            return shadow_pose(ball), ball, v2(0.0, 0.25), None
        case 4:
            ball = field_point(0.6, 0.1)
            behind = ball + (ball - goal_point(0.0)).unit() * 0.08
            theta = (goal_point(0.3) - behind).angle()
            return shadow_pose(ball), ball, ZERO, Pose(position=behind, theta=theta)
        case 5:
            ball = field_point(0.8, 0.1)
            home = shadow_pose(ball)
            out = (home.position - goal_point(0.0)).unit()
            knocked = home.position + out * 0.1 + out.rotated(math.pi / 2) * 0.12
            return Pose(position=knocked, theta=home.theta + 0.8), ball, ZERO, None
        case 6:
            robot = Pose(position=field_point(-0.05, 0.1), theta=0.0)
            return robot, field_point(0.8, 0.0), ZERO, None
        case 7:
            ball = field_point(0.34, 0.1)
            far = Pose(position=v2(0.6, 0.0), theta=math.pi)
            return shadow_pose(ball), ball, ZERO, far
        case _:
            robot = Pose(position=field_point(0.2, -0.1), theta=0.0)
            return robot, field_point(0.7, 0.2), ZERO, None


def to_screen(p: Vec2) -> tuple[int, int]:
    f = get_config().field
    return (
        round(FIELD_ORIGIN[0] + (p.x + f.length / 2) * SCALE),
        round(FIELD_ORIGIN[1] + (f.width / 2 - p.y) * SCALE),
    )


def to_world(px: tuple[int, int]) -> Vec2:
    f = get_config().field
    return v2(
        (px[0] - FIELD_ORIGIN[0]) / SCALE - f.length / 2,
        f.width / 2 - (px[1] - FIELD_ORIGIN[1]) / SCALE,
    )


def metres(d: float) -> int:
    return max(1, round(d * SCALE))


def arrow(surf: pygame.Surface, color, start: Vec2, end: Vec2, width: int = 2) -> None:
    a, b = to_screen(start), to_screen(end)
    pygame.draw.line(surf, color, a, b, width)
    if (end - start).norm() < 1e-6:
        return
    back = (start - end).unit() * 0.025
    for side in (0.5, -0.5):
        pygame.draw.line(surf, color, b, to_screen(end + back.rotated(side)), width)


def dashed(surf: pygame.Surface, color, start: Vec2, end: Vec2, dash: float = 0.02) -> None:
    length = (end - start).norm()
    if length < 1e-6:
        return
    step = (end - start).unit()
    t = 0.0
    while t < length:
        a, b = start + step * t, start + step * min(t + dash, length)
        pygame.draw.line(surf, color, to_screen(a), to_screen(b), 1)
        t += 2 * dash


def zone_surface() -> pygame.Surface:
    """Allowed area (green tint) and defence zone (outline), sampled through the real model."""
    f = get_config().field
    zone = get_field_model()
    surf = pygame.Surface(WINDOW, pygame.SRCALPHA)
    cell = 0.01
    n_x, n_y = round(f.length / cell), round(f.width / cell)
    for i in range(n_x):
        for j in range(n_y):
            p = v2(-f.length / 2 + (i + 0.5) * cell, -f.width / 2 + (j + 0.5) * cell)
            if zone.outside_by(p) <= 0.0:
                color = (120, 220, 255, 46)
            elif zone.in_defense_zone(p):
                color = (255, 255, 255, 14)
            else:
                continue
            x, y = to_screen(v2(p.x - cell / 2, p.y + cell / 2))
            surf.fill(color, pygame.Rect(x, y, metres(cell) + 1, metres(cell) + 1))
    return surf


def draw_field(surf: pygame.Surface, zones: pygame.Surface) -> None:
    f = get_config().field
    top_left = to_screen(v2(-f.length / 2, f.width / 2))
    pygame.draw.rect(surf, FIELD, (*top_left, metres(f.length), metres(f.width)))
    surf.blit(zones, (0, 0))
    pygame.draw.rect(surf, LINE, (*top_left, metres(f.length), metres(f.width)), 2)
    mid_top, mid_bottom = to_screen(v2(0, f.width / 2)), to_screen(v2(0, -f.width / 2))
    pygame.draw.line(surf, (90, 140, 100), mid_top, mid_bottom, 1)
    for side, color in ((f.own_goal_side, (120, 200, 255)), (-f.own_goal_side, (200, 200, 200))):
        x = side * f.length / 2
        a = to_screen(v2(x, f.goal_width / 2))
        b = to_screen(v2(x + side * 0.06, -f.goal_width / 2))
        rect = pygame.Rect(min(a[0], b[0]), a[1], abs(b[0] - a[0]), b[1] - a[1])
        pygame.draw.rect(surf, color, rect, 3)
    centre, half = field_geometry().goal_center, v2(0, f.goal_width / 2)
    for post in (centre + half, centre - half):
        pygame.draw.circle(surf, (120, 200, 255), to_screen(post), 4)
    top = to_screen(v2(centre.x, f.width / 2))
    text = pygame.font.SysFont("dejavusans", 14).render("наши ворота", True, LINE)
    left = top[0] - text.get_width() // 2
    surf.blit(text, (max(4, min(PANEL_X - text.get_width() - 20, left)), top[1] - 22))


def draw_arc(surf: pygame.Surface, sim: VisualSim) -> None:
    arcs, arc = get_arc_model(), sim.usecase.arc
    center = to_screen(arc.center)
    for r in {arc.r_min, arc.r_max}:
        pygame.draw.circle(surf, (70, 110, 80), center, metres(r), 1)
    limit = arcs.phi_max(arc)
    points = [to_screen(arcs.point_at(arc, -limit + 2 * limit * k / 60)) for k in range(61)]
    pygame.draw.lines(surf, (250, 250, 160), False, points, 3)
    pygame.draw.circle(surf, (250, 250, 160), center, 3)
    if sim.ball is not None:
        dashed(surf, (200, 200, 140), arc.center, sim.ball)
        pygame.draw.circle(surf, (250, 250, 160), to_screen(arcs.shadow(arc, sim.ball)), 5, 1)


def draw_trail(surf: pygame.Surface, sim: VisualSim, decisions: list[Decision]) -> None:
    poses = sim.result.robot[-TRAIL_TICKS:]
    modes = decisions[-TRAIL_TICKS:]
    for (a, b), d in zip(itertools.pairwise(poses), modes[1:], strict=False):
        color = MODES[d.mode][0]
        pygame.draw.line(surf, color, to_screen(a.position), to_screen(b.position), 2)


def draw_hitter(surf: pygame.Surface, sim: VisualSim) -> None:
    if sim.hitter is None:
        return
    h = sim.hitter
    pygame.draw.circle(surf, HITTER, to_screen(h.position), metres(0.09), 2)
    arrow(surf, HITTER, h.position, h.position + heading_vector(h.theta) * 0.12)
    if sim.ball is not None:
        dashed(surf, (200, 90, 90), sim.ball, sim.ball + heading_vector(h.theta) * 1.2, 0.015)


def draw_ball(surf: pygame.Surface, sim: VisualSim) -> None:
    if sim.ball is None:
        return
    color = BALL if sim.view_ball_visible else (120, 90, 60)
    pygame.draw.circle(surf, color, to_screen(sim.ball), max(5, metres(BALL_RADIUS)))
    if sim.ball_velocity.norm() > 0.01:
        arrow(surf, BALL, sim.ball, sim.ball + sim.ball_velocity * 0.5, 2)
    seen = sim.snapshot.ball if sim.snapshot is not None else None
    if seen is None:
        return
    pygame.draw.circle(surf, (255, 255, 255), to_screen(seen.position), 8, 1)
    if seen.speed() > 0.01:
        arrow(surf, (255, 255, 255), seen.position, seen.position + seen.velocity * 0.5, 1)
    threat = get_predictor().shot_on_goal(seen, get_config().field.post_margin)
    if threat is not None:
        dashed(surf, (255, 120, 60), seen.position, threat.crossing, 0.012)
        pygame.draw.circle(surf, (255, 120, 60), to_screen(threat.crossing), 6, 2)


def draw_ghosts(surf: pygame.Surface, sim: VisualSim) -> None:
    """With the field link: the last frame vision delivered and where the logic thinks it is."""
    if sim.link is None:
        return
    c = get_config().robot
    for pose, color in (
        (sim.seen_robot, GHOST),
        (sim.snapshot.robot.pose if sim.snapshot and sim.snapshot.robot else None, BELIEF),
    ):
        if pose is None:
            continue
        pygame.draw.circle(surf, color, to_screen(pose.position), metres(c.radius), 1)
        nose = pose.position + heading_vector(pose.theta) * c.radius
        pygame.draw.line(surf, color, to_screen(pose.position), to_screen(nose), 2)


def draw_robot(surf: pygame.Surface, sim: VisualSim, decision: Decision | None) -> None:
    c = get_config().robot
    pose = sim.robot
    color = ROBOT if sim.view_robot_visible else (90, 90, 110)
    centre = to_screen(pose.position)
    pygame.draw.circle(surf, color, centre, metres(c.radius), 2)
    front = heading_vector(pose.theta)
    pygame.draw.circle(surf, (90, 230, 120), to_screen(pose.position + front * c.radius * 0.7), 6)
    pygame.draw.circle(surf, ROBOT, to_screen(pose.position - front * c.body_offset), 6)
    if sim.drive != "holonomic":
        turn = math.pi / 2 if sim.drive == "strafe" else 0.0
        axis = front.rotated(turn) * (c.radius + 0.05)
        dashed(surf, (140, 170, 255), pose.position - axis, pose.position + axis, 0.012)
    if decision is None:
        return
    t = decision.twist
    vx = 0.0 if sim.drive == "strafe" else t.vx
    vy = 0.0 if sim.drive == "tank" else t.vy
    world = v2(vx, vy).rotated(pose.theta)
    if world.norm() > 0.005:
        arrow(surf, (160, 200, 255), pose.position, pose.position + world * 0.5, 3)


def draw_target(surf: pygame.Surface, sim: VisualSim, decision: Decision | None) -> None:
    if decision is None or decision.target is None:
        return
    target = decision.target
    p = to_screen(target.position)
    pygame.draw.line(surf, TARGET, (p[0] - 7, p[1] - 7), (p[0] + 7, p[1] + 7), 2)
    pygame.draw.line(surf, TARGET, (p[0] - 7, p[1] + 7), (p[0] + 7, p[1] - 7), 2)
    arrow(surf, TARGET, target.position, target.position + heading_vector(target.heading) * 0.08)
    dashed(surf, (200, 190, 90), sim.robot.position, target.position, 0.01)
    if target.keep_clear_of is not None:
        clearance = get_config().robot.radius + get_config().modes.shadow.ball_clearance
        ring = to_screen(target.keep_clear_of)
        pygame.draw.circle(surf, (255, 120, 120), ring, metres(clearance), 1)


class Panel:
    def __init__(self) -> None:
        names = "dejavusans,notosans,liberationsans,arial"
        self.big = pygame.font.SysFont(names, 30, bold=True)
        self.mid = pygame.font.SysFont(names, 19, bold=True)
        self.small = pygame.font.SysFont(names, 15)

    def text(self, surf, font, s: str, pos: tuple[int, int], color=TEXT) -> int:
        surf.blit(font.render(s, True, color), pos)
        return pos[1] + font.get_linesize()

    def draw(self, surf, sim: VisualSim, view: View, decisions: list[Decision], goals: int) -> None:
        x, y = PANEL_X, 18
        drive = sim.drive
        y = self.text(surf, self.mid, f"Шасси: {DRIVE_NAMES[drive]}", (x, y))
        speed = SPEEDS[view.speed_index]
        state = "ПАУЗА" if view.paused else f"×{speed:g}"
        status = f"t = {sim.t:6.2f} с   {state}   голов: {goals}"
        y = self.text(surf, self.small, status, (x, y), DIM)
        y += 8
        d = decisions[-1] if decisions else None
        if d is not None:
            color, meaning = MODES[d.mode]
            y = self.text(surf, self.big, d.mode.value, (x, y), color)
            phase = f" · {d.clear_phase.value}" if d.clear_phase is not None else ""
            y = self.text(surf, self.small, f"причина: {d.reason}{phase}", (x, y), DIM)
            y = self.text(surf, self.small, meaning, (x, y))
            if getattr(get_motion_controller(), "_transit", False):
                side = "боком" if drive == "strafe" else "носом или кормой"
                note = f"транзит: еду к цели {side}"
                y = self.text(surf, self.small, note, (x, y), (140, 170, 255))
        y += 10
        y = self.timeline(surf, decisions, (x, y))
        y += 14
        if d is not None:
            t = d.twist
            y = self.text(surf, self.mid, "Команда корпусу", (x, y))
            y = self.text(
                surf,
                self.small,
                f"vx {t.vx:+.2f} м/с   vy {t.vy:+.2f} м/с   ω {t.omega:+.2f} рад/с",
                (x, y),
            )
            y += 6
            y = self.text(surf, self.mid, "ШИМ колёс (на ESP32)", (x, y))
            w = d.wheels
            for name, value in (("fl", w.fl), ("fr", w.fr), ("rl", w.rl), ("rr", w.rr)):
                y = self.bar(surf, name, value, (x, y))
            if drive == "strafe":
                y += 4
                y = self.text(surf, self.mid, "Каналы драйвера", (x, y))
                y = self.bar(surf, "26/27 перёд", (w.fr - w.fl) // 2, (x, y))
                y = self.bar(surf, "33/25 зад", (w.rl - w.rr) // 2, (x, y))
            elif drive == "tank":
                y += 4
                y = self.text(surf, self.mid, "Каналы драйвера (как сейчас)", (x, y))
                y = self.bar(surf, "26/27 правый", (w.fr + w.rr) // 2, (x, y))
                y = self.bar(surf, "33/25 левый", (w.fl + w.rl) // 2, (x, y))
        y += 12
        flags = []
        if not view.robot_visible:
            flags.append("робот не виден")
        if not view.ball_visible:
            flags.append("мяч спрятан")
        if view.noise:
            flags.append("шум зрения 4 мм")
        if view.link != "off":
            flags.append(LINK_NAMES[view.link])
            if view.stalls:
                flags.append("ноутбук подвисает ~1 раз в секунду")
        for flag in flags:
            y = self.text(surf, self.small, flag, (x, y), (255, 180, 90))
        y = self.legend(surf, (x, y + 4))
        y += 8
        for line in SCENARIOS:
            marker = "▶ " if line.startswith(str(view.scenario)) else "   "
            y = self.text(surf, self.small, marker + line, (x, y), DIM)
        y = WINDOW[1] - len(HELP) * self.small.get_linesize() - 10
        for line in HELP:
            self.text(surf, self.small, line, (FIELD_ORIGIN[0], y), DIM)
            y += self.small.get_linesize()

    def timeline(self, surf, decisions: list[Decision], pos: tuple[int, int]) -> int:
        x, y = pos
        recent = decisions[-TIMELINE_TICKS:]
        for i, d in enumerate(recent):
            pygame.draw.line(surf, MODES[d.mode][0], (x + i, y), (x + i, y + 14))
        pygame.draw.rect(surf, DIM, (x - 1, y - 1, TIMELINE_TICKS + 2, 16), 1)
        return self.text(surf, self.small, "режимы за последние 10 с →", (x, y + 18), DIM)

    def bar(self, surf, label: str, value: int, pos: tuple[int, int]) -> int:
        x, y = pos
        self.text(surf, self.small, label, (x, y))
        cx, half = x + BAR_LABEL + 100, 100
        pygame.draw.rect(surf, (60, 64, 72), (cx - half, y + 3, 2 * half, 12))
        width = round(abs(value) / 255 * half)
        color = (90, 200, 120) if value > 0 else (230, 110, 90)
        left = cx if value > 0 else cx - width
        pygame.draw.rect(surf, color, (left, y + 3, width, 12))
        pygame.draw.line(surf, TEXT, (cx, y + 1), (cx, y + 17))
        self.text(surf, self.small, f"{value:+4d}", (cx + half + 8, y))
        return y + 20

    def legend(self, surf, pos: tuple[int, int]) -> int:
        x, y = pos
        items = (
            ((250, 250, 160), "дуга защиты и точка тени"),
            (TARGET, "цель (крест) и курс"),
            ((255, 255, 255), "мяч глазами робота (трекер)"),
            ((255, 120, 60), "прогноз: куда мяч придёт в ворота"),
            ((120, 220, 255), "где роботу можно быть"),
            (GHOST, "робот на последнем кадре зрения (L)"),
            (BELIEF, "робот глазами логики (L)"),
        )
        for color, label in items:
            pygame.draw.rect(surf, color, (x, y + 5, 12, 8))
            y = self.text(surf, self.small, label, (x + 20, y), DIM)
        return y


def main() -> None:
    pygame.init()
    pygame.display.set_caption("Defender — визуальная симуляция")
    screen = pygame.display.set_mode(WINDOW)
    clock = pygame.time.Clock()
    parser = argparse.ArgumentParser(description="Defender: визуальная симуляция")
    parser.add_argument("--chassis", choices=DRIVES, default="tank")
    parser.add_argument("--scenario", type=int, choices=range(1, 8), default=1)
    parser.add_argument("--link", choices=LINKS, default="off")
    parser.add_argument("--stalls", action="store_true", help="ноутбук подвисает (нужен --link)")
    args = parser.parse_args()
    view = View(chassis=args.chassis, scenario=args.scenario, link=args.link, stalls=args.stalls)
    sim = build(view)
    zones = zone_surface()
    panel = Panel()
    drag_from: Vec2 | None = None
    goal_flash = 0.0
    accumulated = 0.0
    goals_seen = 0

    def rebuild() -> None:
        nonlocal sim, zones, accumulated, goals_seen
        sim = build(view)
        zones = zone_surface()
        accumulated = 0.0
        goals_seen = 0

    running = True
    while running:
        frame = clock.tick(60) / 1000.0
        mods = pygame.key.get_mods()
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                key = event.key
                if key in (pygame.K_ESCAPE, pygame.K_q):
                    running = False
                elif key == pygame.K_SPACE:
                    view.paused = not view.paused
                elif key == pygame.K_RIGHT and view.paused:
                    sim.step()
                elif key == pygame.K_c:
                    view.chassis = DRIVES[(DRIVES.index(view.chassis) + 1) % len(DRIVES)]
                    rebuild()
                elif key == pygame.K_r:
                    rebuild()
                elif pygame.K_1 <= key <= pygame.K_7:
                    view.scenario = key - pygame.K_0
                    if view.scenario == 7 and view.chassis == "strafe":
                        view.chassis = "holonomic"
                    rebuild()
                elif key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                    view.speed_index = min(len(SPEEDS) - 1, view.speed_index + 1)
                elif key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                    view.speed_index = max(0, view.speed_index - 1)
                elif key == pygame.K_v:
                    view.robot_visible = not view.robot_visible
                elif key == pygame.K_b:
                    view.ball_visible = not view.ball_visible
                elif key == pygame.K_n:
                    view.noise = not view.noise
                    sim.set_noise(0.004 if view.noise else 0.0)
                elif key == pygame.K_t:
                    view.trail = not view.trail
                elif key == pygame.K_k:
                    view.stalls = not view.stalls
                    if view.link == "off":
                        view.link = "late"
                    rebuild()
                elif key == pygame.K_l:
                    view.link = LINKS[(LINKS.index(view.link) + 1) % len(LINKS)]
                    rebuild()
            elif event.type == pygame.MOUSEBUTTONDOWN and event.pos[0] < PANEL_X - 10:
                point = to_world(event.pos)
                if (event.button == 1 and mods & pygame.KMOD_CTRL) or event.button == 2:
                    inward = field_geometry().inward.angle()
                    sim.robot = Pose(position=point, theta=inward)
                elif event.button == 1:
                    drag_from = point
                elif event.button == 3 and mods & pygame.KMOD_SHIFT:
                    sim.hitter = None
                elif event.button == 3:
                    ball = sim.ball if sim.ball is not None else point
                    theta = (ball - point).angle() if (ball - point).norm() > 1e-3 else math.pi
                    sim.hitter = Pose(position=point, theta=theta)
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1 and drag_from is not None:
                release = to_world(event.pos)
                kick = (release - drag_from) * KICK_GAIN
                sim.place_ball(drag_from, kick if kick.norm() > 0.04 else ZERO)
                drag_from = None

        if not view.paused:
            accumulated += frame * SPEEDS[view.speed_index]
            steps = 0
            while accumulated >= sim.dt and steps < 40:
                sim.step()
                accumulated -= sim.dt
                steps += 1
        if len(sim.result.goals) > goals_seen:
            goals_seen = len(sim.result.goals)
            goal_flash = 1.5
        goal_flash = max(0.0, goal_flash - frame)

        sim.view_robot_visible = view.robot_visible
        sim.view_ball_visible = view.ball_visible
        decisions = sim.result.decisions
        decision = decisions[-1] if decisions else None

        screen.fill(BG)
        draw_field(screen, zones)
        draw_arc(screen, sim)
        if view.trail and len(decisions) > 1:
            draw_trail(screen, sim, decisions)
        draw_target(screen, sim, decision)
        draw_hitter(screen, sim)
        draw_ghosts(screen, sim)
        draw_robot(screen, sim, decision)
        draw_ball(screen, sim)
        if drag_from is not None:
            here = to_world(pygame.mouse.get_pos())
            arrow(screen, (255, 255, 255), drag_from, here, 2)
            speed = (here - drag_from).norm() * KICK_GAIN
            panel.text(screen, panel.small, f"{speed:.2f} м/с", pygame.mouse.get_pos(), TEXT)
        if goal_flash > 0:
            panel.text(screen, panel.big, "ГОЛ", (FIELD_ORIGIN[0] + 400, 20), (255, 90, 90))
        panel.draw(screen, sim, view, decisions, len(sim.result.goals))
        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()
