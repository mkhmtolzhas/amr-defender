"""Plane geometry vocabulary: vectors and poses in the field frame (metres, radians CCW from +X)."""

import math
from dataclasses import dataclass


def wrap_angle(angle: float) -> float:
    """Normalise to (-pi, pi]."""
    wrapped = math.remainder(angle, math.tau)
    return math.pi if wrapped == -math.pi else wrapped


@dataclass(kw_only=True, frozen=True, slots=True)
class Vec2:
    x: float
    y: float

    def __add__(self, other: "Vec2") -> "Vec2":
        return Vec2(x=self.x + other.x, y=self.y + other.y)

    def __sub__(self, other: "Vec2") -> "Vec2":
        return Vec2(x=self.x - other.x, y=self.y - other.y)

    def __mul__(self, k: float) -> "Vec2":
        return Vec2(x=self.x * k, y=self.y * k)

    __rmul__ = __mul__

    def __neg__(self) -> "Vec2":
        return Vec2(x=-self.x, y=-self.y)

    def norm(self) -> float:
        return math.hypot(self.x, self.y)

    def dot(self, other: "Vec2") -> float:
        return self.x * other.x + self.y * other.y

    def cross(self, other: "Vec2") -> float:
        return self.x * other.y - self.y * other.x

    def angle(self) -> float:
        return math.atan2(self.y, self.x)

    def unit(self) -> "Vec2":
        n = self.norm()
        return ZERO if n == 0.0 else Vec2(x=self.x / n, y=self.y / n)

    def rotated(self, angle: float) -> "Vec2":
        c, s = math.cos(angle), math.sin(angle)
        return Vec2(x=c * self.x - s * self.y, y=s * self.x + c * self.y)

    def is_finite(self) -> bool:
        return math.isfinite(self.x) and math.isfinite(self.y)


ZERO = Vec2(x=0.0, y=0.0)


def v2(x: float, y: float) -> Vec2:
    return Vec2(x=x, y=y)


def heading_vector(angle: float) -> Vec2:
    return Vec2(x=math.cos(angle), y=math.sin(angle))


@dataclass(kw_only=True, frozen=True, slots=True)
class Pose:
    """`theta` is always stored normalised to (-pi, pi]."""

    position: Vec2
    theta: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "theta", wrap_angle(self.theta))
