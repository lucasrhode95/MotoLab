"""The road at any distance along a route: height, weather, grip and speed targets."""

from bisect import bisect_right
from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal

if TYPE_CHECKING:
    from .route import Route

SPEED_FIELDS = ("min_speed_mps", "reference_speed_mps", "max_speed_mps")
ENV_FIELDS = (
    "elevation_m",
    "temperature_k",
    "headwind_mps",
    "pressure_pa",
    "sea_level_pressure_pa",
    "curvature_per_m",
)
# Lowest, average and highest speed targets; a missing average is None.
Band = tuple[float, float | None, float]
# "before" turns the target off from the previous point (or the route start)
# up to this point; "after" turns it off from this point to the next one (or
# the route end). Blank keeps the usual step: the value holds until the next point.
TargetOff = Literal["before", "after"] | None


def off_field(field: str) -> str:
    """The ``*_off`` field that switches a speed target off around a point."""
    return field.removesuffix("_mps") + "_off"


@dataclass(frozen=True, slots=True)
class LocalRoad:
    elevation_m: float
    temperature_k: float
    headwind_mps: float
    pressure_pa: float | None
    grade_sin: float
    band: Band | None
    curvature_per_m: float = 0.0


class Series:
    def __init__(self, values: dict[float, float]):
        self.x = sorted(values)
        self.y = [values[x] for x in self.x]

    def at(self, distance: float, *, linear: bool = True) -> tuple[float, float]:
        index = bisect_right(self.x, distance) - 1
        if not linear:
            return self.y[index], 0
        index = min(index, len(self.x) - 2)
        slope = (self.y[index + 1] - self.y[index]) / (
            self.x[index + 1] - self.x[index]
        )
        return self.y[index] + slope * (distance - self.x[index]), slope


class SpeedTarget:
    """One speed target as a step series that can be switched off in places.

    A point's value holds until the next point, and the first value also covers
    the stretch before it. A point can switch the target off before or after it.
    """

    def __init__(self, points: list[tuple[float, float, TargetOff]]):
        self.x = [x for x, _, _ in points]
        self.y = [y for _, y, _ in points]
        self.off = [off for _, _, off in points]

    def at(self, distance: float) -> float | None:
        index = bisect_right(self.x, distance) - 1
        if index < 0:
            return None if self.off[0] == "before" else self.y[0]
        if self.off[index] == "after" or (
            index + 1 < len(self.x) and self.off[index + 1] == "before"
        ):
            return None
        return self.y[index]

    def last_value(self, distance: float) -> float:
        """The value set last before a distance, even where it is switched off."""
        return self.y[max(0, bisect_right(self.x, distance) - 1)]


class RouteLookup:
    def __init__(self, route: "Route"):
        self.length = route.length_m
        self.series = {}
        self.speed = {}
        for field in SPEED_FIELDS:
            points = [
                (
                    point.distance_m,
                    getattr(point, field),
                    getattr(point, off_field(field)),
                )
                for point in route.points
                if getattr(point, field) is not None
            ]
            if points:
                self.speed[field] = SpeedTarget(points)
        defaults = {
            "elevation_m": 0.0,
            "temperature_k": 293.15,
            "headwind_mps": 0.0,
            "curvature_per_m": 0.0,
        }
        authored = route.defaults.model_dump(exclude_none=True)
        values = {field: {} for field in ENV_FIELDS}
        for point in route.points:
            for key, value in point.model_dump(
                exclude_none=True, include=set(ENV_FIELDS)
            ).items():
                values[key][point.distance_m] = value
        for field, points in values.items():
            default = authored.get(field, defaults.get(field))
            if default is None and not points:
                continue
            if default is None and (0.0 not in points or self.length not in points):
                raise ValueError(
                    "Explicit pressure without a default needs both endpoints"
                )
            points.setdefault(0.0, default)
            points.setdefault(self.length, default)
            self.series[field] = Series(points)
        elevation = self.series["elevation_m"]
        for x0, x1, y0, y1 in zip(
            elevation.x, elevation.x[1:], elevation.y, elevation.y[1:]
        ):
            if abs(y1 - y0) >= x1 - x0:
                raise ValueError(
                    f"Elevation change must be smaller than road distance at {x0:g} m"
                )
        self.has_speed = bool(self.speed)
        self.speed_knots = {x for target in self.speed.values() for x in target.x}
        for distance in sorted(self.speed_knots | {0.0}):
            minimum, _, maximum = self.authored_band_at(distance)
            if minimum is not None and maximum is not None and minimum > maximum:
                raise ValueError(
                    f"The minimum speed must not exceed the maximum at {distance:g} m"
                )
        self.events = route.events
        self.road_condition_override = route.road_condition_override
        self.rain_age_override = route.rain_age_override_hours or 0.0
        conditions = [point for point in route.points if point.road_condition]
        self.condition_starts = [point.distance_m for point in conditions]
        # Rain age in hours on a wet stretch, or None where it is dry.
        self.conditions = [
            (point.rain_age_hours or 0.0) if point.road_condition == "wet" else None
            for point in conditions
        ]
        self.condition_knots = (
            set() if self.road_condition_override else set(self.condition_starts)
        )

    def rain_age_at(self, distance: float) -> float | None:
        """Hours since rain where the road is wet, or None where it is dry.

        The override applies to the whole route, with its own rain age.
        """
        if self.road_condition_override:
            return (
                self.rain_age_override
                if self.road_condition_override == "wet"
                else None
            )
        if not self.conditions:
            return None
        index = max(0, bisect_right(self.condition_starts, distance) - 1)
        return self.conditions[index]

    def authored_band_at(self, distance: float) -> tuple[float | None, ...] | None:
        """The (min, average, max) targets at a distance; None where off or unset."""
        return tuple(
            self.speed[field].at(distance) if field in self.speed else None
            for field in SPEED_FIELDS
        )

    def band_at(self, distance: float) -> Band | None:
        """Effective (min, average, max) speeds at a distance, or None.

        A missing minimum is 0 and a missing maximum is infinite, so neither
        adds a penalty. A missing average stays None: no tracking penalty. The
        average is clamped between the minimum and maximum, so a speed limit
        caps a faster traffic pace.
        """
        minimum, average, maximum = self.authored_band_at(distance)
        if minimum is None and average is None and maximum is None:
            return None
        minimum = 0.0 if minimum is None else minimum
        maximum = float("inf") if maximum is None else maximum
        if average is not None:
            average = max(minimum, min(average, maximum))
        return minimum, average, maximum

    def at(self, distance_m: float) -> LocalRoad:
        if not 0 <= distance_m <= self.length:
            raise ValueError("Distance is outside the route")
        elevation, slope = self.series["elevation_m"].at(distance_m)
        temperature = self.series["temperature_k"].at(distance_m)[0]
        pressure = None
        if "pressure_pa" in self.series:
            pressure = self.series["pressure_pa"].at(distance_m)[0]
        elif "sea_level_pressure_pa" in self.series:
            sea_level_pressure = self.series["sea_level_pressure_pa"].at(distance_m)[0]
            ratio = max(1e-6, 1 - 0.0065 * elevation / temperature)
            pressure = sea_level_pressure * ratio**5.25588
        return LocalRoad(
            elevation,
            temperature,
            self.series["headwind_mps"].at(distance_m)[0],
            pressure,
            slope,
            self.band_at(distance_m),
            self.series["curvature_per_m"].at(distance_m)[0],
        )
