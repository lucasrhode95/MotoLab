"""A route as saved: points, lights, stops and waves."""

from typing import Annotated, Literal, Self

from pydantic import Field, model_validator

from .road import SPEED_FIELDS, RouteLookup, TargetOff, off_field
from .units import Fraction, Input, Name

# Points along the map track: distance, latitude and longitude.
Track = list[tuple[float, float, float]]


class Conditions(Input):
    curvature_per_m: Annotated[float, Field(ge=0, le=1)] | None = None
    elevation_m: Annotated[float, Field(ge=-500, le=5000)] | None = None
    temperature_k: Annotated[float, Field(ge=233.15, le=333.15)] | None = None
    headwind_mps: Annotated[float, Field(ge=-60, le=60)] | None = None
    pressure_pa: Annotated[float, Field(ge=50000, le=110000)] | None = None
    sea_level_pressure_pa: Annotated[float, Field(ge=80000, le=110000)] | None = None


class Point(Conditions):
    distance_m: Annotated[float, Field(ge=0)]
    min_speed_mps: Annotated[float, Field(ge=0, le=300)] | None = None
    reference_speed_mps: Annotated[float, Field(gt=0, le=300)] | None = None
    max_speed_mps: Annotated[float, Field(gt=0, le=500)] | None = None
    min_speed_off: TargetOff = None
    reference_speed_off: TargetOff = None
    max_speed_off: TargetOff = None
    # Dry or wet from this point until the next one that sets it. The first
    # value also covers the start; a route without any is dry.
    road_condition: Literal["dry", "wet"] | None = None
    # Hours since rain on a wet point. Blank is 0: fully wet. The road dries
    # over the Simulation drying time.
    rain_age_hours: Annotated[float, Field(ge=0, le=168)] | None = None

    @model_validator(mode="after")
    def check_target_off(self) -> Self:
        for field in SPEED_FIELDS:
            if getattr(self, off_field(field)) and getattr(self, field) is None:
                raise ValueError(f"{off_field(field)} needs a {field} value")
        if self.rain_age_hours is not None and self.road_condition != "wet":
            raise ValueError("rain_age_hours needs a wet road_condition")
        return self


class RouteEvent(Input):
    distance_m: Annotated[float, Field(ge=0)]
    kind: Literal["traffic_light", "stop_sign", "give_way", "level_crossing"]
    # How a traffic light behaves; the other kinds ignore it.
    mode: Literal["probabilistic", "open", "closed"] = "probabilistic"
    cycle_s: Annotated[float, Field(ge=30, le=300)] | None = None
    green_share: Annotated[float, Field(gt=0, lt=1)] | None = None
    amber_s: Annotated[float, Field(ge=3, le=6)] | None = None
    countdown: bool = False
    probability_closed: Fraction | None = None
    wait_s: Annotated[float, Field(ge=0, le=3600)] | None = None
    wave: str | None = None
    source: str = Field(default="", max_length=100)

    @property
    def is_uncertain(self) -> bool:
        """A light whose colour is only known on seeing it."""
        return self.kind == "traffic_light" and self.mode == "probabilistic"

    @property
    def always_stops(self) -> bool:
        return self.kind == "stop_sign" or (
            self.kind == "traffic_light" and self.mode == "closed"
        )

    @property
    def may_stop(self) -> bool:
        return self.always_stops or self.is_uncertain


class Wave(Input):
    """Lights timed so a rider at speed_mps meets green after the head light."""

    name: Annotated[str, Field(min_length=1, max_length=20)]
    speed_mps: Annotated[float, Field(gt=0, le=50)]


class Waypoint(Input):
    """A stop chosen on the map, kept so the map page can reopen the route.

    A wait above zero also adds a halting stop-sign event. A zero wait passes
    through: it only steers the road path.
    """

    distance_m: Annotated[float, Field(gt=0)]
    wait_s: Annotated[float, Field(ge=0, le=3600)]


class Route(Input):
    schema_version: Literal[1]
    osm_data_status: Literal["live", "cached", "unavailable"] | None = None
    name: Name | None = None
    length_m: Annotated[float, Field(gt=0, le=1_000_000)]
    time_goal_s: Annotated[float, Field(ge=0.06, le=86400)] | None = None
    # Dry or wet for the whole route, in place of the points' road condition.
    road_condition_override: Literal["dry", "wet"] | None = None
    # Hours since rain for a wet override. Blank is 0: fully wet.
    rain_age_override_hours: Annotated[float, Field(ge=0, le=168)] | None = None
    defaults: Conditions = Field(default_factory=Conditions)
    points: list[Point] = Field(default_factory=list, max_length=100_000)
    # Provenance and geometry from a route provider; the physics ignores them.
    source: str = Field(default="", max_length=500)
    track: Track = Field(
        default_factory=list, max_length=100_000
    )  # (distance_m, latitude_deg, longitude_deg)
    events: list[RouteEvent] = Field(default_factory=list, max_length=20000)
    waves: list[Wave] = Field(default_factory=list, max_length=100)
    # The map stops in route order, with their distance along the track.
    waypoints: list[Waypoint] = Field(default_factory=list, max_length=10)
    # The shares of each mapped limit that became the minimum and the average
    # speed target. The map page reopens with them; the physics reads the points
    # they produced.
    min_speed_fraction: Fraction | None = None
    usual_speed_fraction: Fraction | None = None

    @model_validator(mode="after")
    def check_path(self) -> Self:
        stops = [waypoint.distance_m for waypoint in self.waypoints]
        if any(a >= b for a, b in zip(stops, stops[1:])) or (
            stops and stops[-1] >= self.length_m
        ):
            raise ValueError("Waypoint distances must increase inside the route")
        if (
            self.rain_age_override_hours is not None
            and self.road_condition_override != "wet"
        ):
            raise ValueError(
                "rain_age_override_hours needs a wet road_condition_override"
            )
        distances = [p.distance_m for p in self.points]
        if any(a >= b for a, b in zip(distances, distances[1:])) or (
            distances and distances[-1] > self.length_m
        ):
            raise ValueError("Route point distances must increase within the route")
        if self.track and (
            len(self.track) < 2
            or self.track[0][0] != 0
            or any(a[0] >= b[0] for a, b in zip(self.track, self.track[1:]))
            or any(
                not (-90 <= lat <= 90 and -180 <= lon <= 180)
                for _, lat, lon in self.track
            )
        ):
            raise ValueError(
                "The map track must start at zero with increasing distances and valid coordinates"
            )
        RouteLookup(self)
        if any(event.distance_m > self.length_m for event in self.events):
            raise ValueError("Route event distances must fall within the route")
        if any(
            event.distance_m in (0, self.length_m) and event.may_stop
            for event in self.events
        ):
            raise ValueError(
                "A stop sign or light that can close must be inside the route, "
                "with distance to approach it and continue after the wait."
            )
        distances = sorted(event.distance_m for event in self.events)
        if any(right - left < 5 for left, right in zip(distances, distances[1:])):
            raise ValueError("Route events must be at least 5 m apart")
        names = [wave.name for wave in self.waves]
        if len(set(names)) != len(names):
            raise ValueError("Wave names must be unique")
        known = set(names)
        for event in self.events:
            if event.wave is None:
                continue
            if event.wave not in known:
                raise ValueError(
                    f"The event at {event.distance_m:g} m names an unknown wave {event.wave!r}"
                )
            if event.kind != "traffic_light":
                raise ValueError(
                    f"Only traffic lights can join a wave; the "
                    f"{event.kind.replace('_', ' ')} at {event.distance_m:g} m cannot"
                )
            if not event.is_uncertain:
                raise ValueError(
                    f"Only probabilistic lights can join a wave; the light at "
                    f"{event.distance_m:g} m is {event.mode}"
                )
        members = {}
        for event in self.events:
            if event.wave is not None:
                members.setdefault(event.wave, []).append(event)
        for wave in self.waves:
            wave_members = sorted(
                members.get(wave.name, []), key=lambda item: item.distance_m
            )
            if len(wave_members) < 2:
                raise ValueError(f"Wave {wave.name} needs at least two traffic lights")
            for event in wave_members[1:]:
                if (
                    event.cycle_s is not None
                    or event.green_share is not None
                    or event.amber_s is not None
                    or event.probability_closed is not None
                    or event.countdown
                ):
                    raise ValueError(
                        f"The light at {event.distance_m:g} m is in wave {wave.name}; "
                        "its timings come from the head light"
                    )
            for left, right in zip(wave_members, wave_members[1:]):
                if right.distance_m - left.distance_m <= 30:
                    raise ValueError(
                        f"Lights in wave {wave.name} must be more than 30 m apart"
                    )
        return self
