"""The defence arc: a semicircle around our goal centre, radius set by the ball (FR-015, FR-016).

Points on the arc are addressed by the angle `phi` from the inward direction, counter-clockwise
positive. The working part is |phi| <= phi_max: lateral offset within `lateral_limit` and depth at
least the robot radius, so every working point is inside the allowed area and the robot standing
at the clamped end of the arc still counts as being on it.
"""

import math
from abc import ABC, abstractmethod
from dataclasses import replace

from defender.core.config import factory, get_config
from defender.entities.field import Arc, FieldGeometry
from defender.entities.geometry import Vec2
from defender.services.field_model import allowed_lateral, field_geometry
from defender.services.geometry import clamp, ray_circle


class ArcModel(ABC):
    @abstractmethod
    def initial(self) -> Arc:
        """Arc before any ball has been seen."""
        raise NotImplementedError()

    @abstractmethod
    def update(self, arc: Arc, ball: Vec2 | None, *, frozen: bool) -> Arc:
        """New smoothed radius for the ball distance.

        `frozen` keeps the radius (during an intercept). It is also kept while the ball is inside
        the arc: shrinking then would pull the arc onto the ball and push it into our goal.
        """
        raise NotImplementedError()

    @abstractmethod
    def angle_of(self, arc: Arc, point: Vec2) -> float:
        """Angle of the point around the arc centre, measured from the inward direction."""
        raise NotImplementedError()

    @abstractmethod
    def phi_max(self, arc: Arc) -> float:
        """Half-width of the working part, in radians."""
        raise NotImplementedError()

    @abstractmethod
    def point_at(self, arc: Arc, phi: float) -> Vec2:
        """Point of the working part at `phi` (clamped)."""
        raise NotImplementedError()

    @abstractmethod
    def shadow(self, arc: Arc, ball: Vec2) -> Vec2:
        """Where the line from the goal centre to the ball meets the working part."""
        raise NotImplementedError()

    @abstractmethod
    def intersect_ray(self, arc: Arc, origin: Vec2, direction: Vec2) -> Vec2 | None:
        """First ray crossing with the arc in front of the goal, clamped to the working part."""
        raise NotImplementedError()

    @abstractmethod
    def nearest(self, arc: Arc, point: Vec2) -> Vec2:
        """Closest point of the working part."""
        raise NotImplementedError()

    @abstractmethod
    def distance_from(self, arc: Arc, point: Vec2) -> float:
        """Distance to the working part."""
        raise NotImplementedError()

    @abstractmethod
    def tangent(self, arc: Arc, phi: float) -> Vec2:
        """Unit tangent at `phi`, pointing towards increasing `phi`."""
        raise NotImplementedError()


class SemicircleArc(ArcModel):
    def __init__(
        self,
        *,
        field: FieldGeometry,
        r_min: float,
        r_max: float,
        d_near: float,
        d_far: float,
        smoothing: float,
        lateral_limit: float,
    ) -> None:
        self._field = field
        self._r_min = r_min
        self._r_max = r_max
        self._d_near = d_near
        self._d_far = d_far
        self._smoothing = smoothing
        self._lateral = lateral_limit

    def initial(self) -> Arc:
        return Arc(
            center=self._field.goal_center,
            radius=self._r_max,
            r_min=self._r_min,
            r_max=self._r_max,
            lateral_limit=self._lateral,
        )

    def update(self, arc: Arc, ball: Vec2 | None, *, frozen: bool) -> Arc:
        if frozen or ball is None:
            return arc
        distance = (ball - arc.center).norm()
        if distance < arc.radius + self._field.robot_radius:
            return arc
        share = clamp((distance - self._d_near) / (self._d_far - self._d_near), 0.0, 1.0)
        wanted = self._r_min + share * (self._r_max - self._r_min)
        radius = arc.radius + self._smoothing * (wanted - arc.radius)
        return replace(arc, radius=clamp(radius, self._r_min, self._r_max))

    def angle_of(self, arc: Arc, point: Vec2) -> float:
        rel = point - arc.center
        inward = self._field.inward
        return math.atan2(inward.cross(rel), inward.dot(rel))

    def phi_max(self, arc: Arc) -> float:
        r = arc.radius
        lateral = math.asin(min(1.0, arc.lateral_limit / r))
        depth = math.acos(min(1.0, self._field.robot_radius / r))
        return min(lateral, depth)

    def point_at(self, arc: Arc, phi: float) -> Vec2:
        limit = self.phi_max(arc)
        phi = clamp(phi, -limit, limit)
        return arc.center + self._field.inward.rotated(phi) * arc.radius

    def shadow(self, arc: Arc, ball: Vec2) -> Vec2:
        return self.point_at(arc, self.angle_of(arc, ball))

    def intersect_ray(self, arc: Arc, origin: Vec2, direction: Vec2) -> Vec2 | None:
        for t in ray_circle(origin, direction, arc.center, arc.radius):
            point = origin + direction * t
            if self._field.depth(point) >= 0.0:
                return self.point_at(arc, self.angle_of(arc, point))
        return None

    def nearest(self, arc: Arc, point: Vec2) -> Vec2:
        return self.point_at(arc, self.angle_of(arc, point))

    def distance_from(self, arc: Arc, point: Vec2) -> float:
        return (point - self.nearest(arc, point)).norm()

    def tangent(self, arc: Arc, phi: float) -> Vec2:
        return self._field.inward.rotated(phi + math.pi / 2)


@factory
def get_arc_model() -> ArcModel:
    c = get_config()
    field = field_geometry()
    return SemicircleArc(
        field=field,
        r_min=c.arc.r_min,
        r_max=c.arc.r_max,
        d_near=c.arc.d_near,
        d_far=c.arc.d_far,
        smoothing=c.arc.radius_smoothing,
        lateral_limit=allowed_lateral(field),
    )
