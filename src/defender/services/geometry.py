"""Intersections and angle helpers shared by the arc, predictor and behaviours."""

import math

from defender.entities.geometry import Vec2, wrap_angle

__all__ = [
    "angle_error",
    "bearing",
    "clamp",
    "closest_point_on_segment",
    "ray_circle",
    "ray_line_x",
    "wrap_angle",
]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def bearing(origin: Vec2, to: Vec2) -> float:
    return (to - origin).angle()


def angle_error(target: float, current: float) -> float:
    return wrap_angle(target - current)


def ray_circle(origin: Vec2, direction: Vec2, center: Vec2, radius: float) -> list[float]:
    """Ray parameters t >= 0 (in units of |direction|) where the ray meets the circle, ascending."""
    d = direction
    f = origin - center
    a = d.dot(d)
    if a == 0.0:
        return []
    b = 2.0 * f.dot(d)
    c = f.dot(f) - radius * radius
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return []
    root = math.sqrt(disc)
    ts = sorted(((-b - root) / (2.0 * a), (-b + root) / (2.0 * a)))
    return [t for t in ts if t >= 0.0]


def ray_line_x(origin: Vec2, direction: Vec2, x: float) -> tuple[float, Vec2] | None:
    """Where the ray crosses the vertical line `x` (the goal line), if it does going forward."""
    if direction.x == 0.0:
        return None
    t = (x - origin.x) / direction.x
    if t < 0.0:
        return None
    return t, origin + direction * t


def closest_point_on_segment(p: Vec2, a: Vec2, b: Vec2) -> Vec2:
    ab = b - a
    denom = ab.dot(ab)
    if denom == 0.0:
        return a
    t = clamp((p - a).dot(ab) / denom, 0.0, 1.0)
    return a + ab * t
