"""Versioned inputs and route lookup shared by the engine and application."""

from bisect import bisect_right
from dataclasses import dataclass
from math import pi
from typing import Annotated, Any, Literal, Self

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, model_validator

RPM_TO_RAD_S = 2 * pi / 60
POWER_UNITS = {"cv": 735.49875, "kW": 1000.0, "hp": 745.699872}
TORQUE_UNITS = {"kgf_m": 9.80665, "Nm": 1.0}
SPEED_FIELDS = ("min_speed_mps", "reference_speed_mps", "max_speed_mps")
ENV_FIELDS = (
    "elevation_m",
    "temperature_k",
    "headwind_mps",
    "pressure_pa",
    "sea_level_pressure_pa",
    "curvature_per_m",
)
Numeric = float | np.ndarray
# Lowest, average and highest speed targets; a missing average is None.
Band = tuple[float, float | None, float]
# Points along the map track: distance, latitude and longitude.
Track = list[tuple[float, float, float]]
Positive = Annotated[float, Field(gt=0)]
Fraction = Annotated[float, Field(ge=0, le=1)]
Name = Annotated[str, Field(min_length=1, max_length=80)]


class Input(BaseModel):
    model_config = ConfigDict(
        extra="forbid", allow_inf_nan=False, str_strip_whitespace=True
    )


class CatalogPower(Input):
    value: Positive
    unit: Literal["cv", "kW", "hp"]
    rpm: Positive


class CatalogTorque(Input):
    value: Positive
    unit: Literal["kgf_m", "Nm"]
    rpm: Positive


class TorqueSample(Input):
    rpm: Positive
    torque_nm: Positive | None = None
    power_w: Positive | None = None

    @model_validator(mode="after")
    def one_measurement(self) -> Self:
        if (self.torque_nm is None) == (self.power_w is None):
            raise ValueError("Each crankshaft sample needs either torque_nm or power_w")
        return self

    @property
    def torque(self) -> float:
        return (
            self.torque_nm
            if self.torque_nm is not None
            else self.power_w / (self.rpm * RPM_TO_RAD_S)
        )


class Carburetor(Input):
    """Fixed-jet metering: fuel follows air volume, so mixture richens as air thins."""

    kind: Literal["carburetor"] = "carburetor"
    part_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.08
    idle_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.15
    full_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.15
    jetting_air_density_kg_m3: Annotated[float, Field(ge=0.6, le=1.5)] = 1.225
    # Provisional drivability terms, to be calibrated with roll-on tests.
    # Wide throttle is penalized below idle + lug_ceiling_fraction * (rated - idle).
    lug_ceiling_fraction: Fraction = 0.25
    # A throttle opening hesitates for tip_in_lag_s plus tip_in_cycles power
    # cycles, scaled by the opening, and burns tip_in_enrichment extra fuel then.
    tip_in_cycles: Annotated[float, Field(ge=0, le=100)] = 10
    tip_in_lag_s: Annotated[float, Field(ge=0, le=2)] = 0.1
    tip_in_enrichment: Annotated[float, Field(ge=0, le=1)] = 0.2


class FuelInjection(Input):
    """Closed-loop metering with altitude compensation and overrun fuel cut-off."""

    kind: Literal["injection"] = "injection"
    part_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    idle_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    full_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.10
    fuel_cut_rpm: Annotated[float, Field(ge=0, le=24000)] | None = 2000
    # Provisional drivability terms, to be calibrated with roll-on tests.
    # Wide throttle is penalized below idle + lug_ceiling_fraction * (rated - idle).
    lug_ceiling_fraction: Fraction = 0.125
    # A throttle opening hesitates for tip_in_lag_s plus tip_in_cycles power
    # cycles, scaled by the opening, and burns tip_in_enrichment extra fuel then.
    tip_in_cycles: Annotated[float, Field(ge=0, le=100)] = 3
    tip_in_lag_s: Annotated[float, Field(ge=0, le=2)] = 0.05
    tip_in_enrichment: Annotated[float, Field(ge=0, le=1)] = 0.05


class StartStop(Input):
    enabled: bool = False
    minimum_stop_s: Annotated[float, Field(ge=0, le=60)] = 3
    restart_fuel_idle_s: Annotated[float, Field(ge=0, le=60)] = 5


FuelSystem = Annotated[Carburetor | FuelInjection, Field(discriminator="kind")]


class FrictionMep(Input):
    """Mechanical friction mean effective pressure, a + b·krpm + c·krpm², in bar."""

    constant_bar: Annotated[float, Field(ge=0, le=5)] = 0.6
    per_krpm_bar: Annotated[float, Field(ge=0, le=1)] = 0.10
    per_krpm2_bar: Annotated[float, Field(ge=0, le=0.2)] = 0.012


class Engine(Input):
    displacement_cc: Annotated[float, Field(ge=20, le=8500)]
    cylinders: Annotated[int, Field(ge=1, le=16)]
    compression_ratio: Annotated[float, Field(ge=4, le=18)]
    idle_rpm: Annotated[float, Field(ge=400, le=4000)]
    redline_rpm: Annotated[float, Field(gt=400, le=24000)]
    peak_power: CatalogPower | None = None
    peak_torque: CatalogTorque | None = None
    samples: list[TorqueSample] = Field(default_factory=list, max_length=200)
    fuel_system: FuelSystem = Field(default_factory=Carburetor)
    # A measured value. Blank estimates it from the compression and cylinder size.
    indicated_efficiency: Annotated[float, Field(ge=0.15, le=0.5)] | None = None
    friction: FrictionMep = Field(default_factory=FrictionMep)
    closed_pumping_mep_bar: Annotated[float, Field(ge=0, le=1.0)] = 0.8
    crank_inertia_kg_m2: Annotated[float, Field(gt=0, le=1)] = 0.006
    # Alternator, ignition and lights drawn from the crankshaft whenever it turns.
    accessory_power_w: Annotated[float, Field(ge=0, le=5000)] = 100


class Gearing(Input):
    """Ratios and losses shared by manual and automatic gearboxes."""

    primary_ratio: Annotated[float, Field(ge=0.1, le=20)]
    final_ratio: Annotated[float, Field(ge=0.1, le=20)]
    gears: list[Annotated[float, Field(ge=0.25, le=10)]] = Field(
        min_length=1, max_length=10
    )
    # Share of the torque that survives the loaded gears, chain and joints.
    efficiency: Annotated[float, Field(ge=0.5, le=1)] = 0.91
    # Oil churning and bearings: torque lost at the gearbox input at any load.
    drag_nm: Annotated[float, Field(ge=0, le=50)] = 0
    drag_nm_per_krpm: Annotated[float, Field(ge=0, le=10)] = 0

    @model_validator(mode="after")
    def descending_gears(self) -> Self:
        if any(a <= b for a, b in zip(self.gears, self.gears[1:])):
            raise ValueError("Gear ratios must decrease from first to highest gear")
        return self


class ManualGearbox(Gearing):
    kind: Literal["manual"]
    shift_time_s: Annotated[float, Field(ge=0.1, le=2)] = 0.35
    click_time_s: Annotated[float, Field(ge=0.05, le=2)] = 0.25
    clutch_capacity_nm: Annotated[float, Field(gt=0, le=3000)] = 16
    # Fixed part of every clutch re-engagement, before the inertia-dependent sync.
    clutch_engage_s: Annotated[float, Field(ge=0, le=1)] = 0.28


class AutomaticGearbox(Gearing):
    """Planetary gearbox behind a torque converter. It picks its own gears."""

    kind: Literal["automatic"]
    # Engine speed at full throttle with the car held still.
    stall_rpm: Annotated[float, Field(ge=1000, le=5000)] = 2300
    # How much the converter multiplies torque at that point.
    stall_torque_ratio: Annotated[float, Field(ge=1, le=3)] = 1.9
    # Gearbox input speed above which the converter locks, from second gear up.
    lockup_rpm: Annotated[float, Field(ge=500, le=5000)] = 1200


Gearbox = Annotated[ManualGearbox | AutomaticGearbox, Field(discriminator="kind")]


class ChassisBase(Input):
    """Fields and checks shared by every road vehicle."""

    mass_basis: Literal["running_order", "dry"] = "running_order"
    wheel_inertia_kg_m2: Annotated[float, Field(ge=0, le=10)] = 0.7
    rear_share: Annotated[float, Field(ge=0.1, le=0.9)] = 0.55
    rolling_coefficient: Annotated[float, Field(ge=0.003, le=0.2)]
    grip_coefficient: Annotated[float, Field(ge=0.1, le=1.5)] = 0.75
    brake_limit_mps2: Annotated[float, Field(gt=0, le=15)] = 6

    @model_validator(mode="after")
    def mass_reference(self) -> Self:
        if self.reference_fuel_l > self.tank_l:
            raise ValueError("Reference fuel exceeds tank capacity")
        if self.mass_basis == "dry" and self.reference_fuel_l:
            raise ValueError("Dry mass cannot include reference fuel")
        if self.mass_basis == "running_order" and self.operating_fluids_kg:
            raise ValueError("Running-order mass already includes operating fluids")
        return self


class MotorcycleChassis(ChassisBase):
    reference_mass_kg: Annotated[float, Field(ge=20, le=1000)]
    reference_fuel_l: Annotated[float, Field(ge=0, le=80)] = 0
    operating_fluids_kg: Annotated[float, Field(ge=0, le=20)] = 0
    tank_l: Annotated[float, Field(gt=0, le=80)]
    wheel_radius_m: Annotated[float, Field(ge=0.12, le=0.6)]
    cg_height_m: Annotated[float, Field(ge=0.1, le=2.5)] = 0.59
    wheelbase_m: Annotated[float, Field(ge=0.5, le=3)] = 1.285
    drag_area_m2: Annotated[float, Field(ge=0.1, le=2)]

    def driven_load_n(self, normal_n: Numeric, transfer_n: Numeric) -> Numeric:
        """Vertical load on the driven rear wheel, given the load moved rearward."""
        return normal_n * self.rear_share + transfer_n


class CarChassis(ChassisBase):
    reference_mass_kg: Annotated[float, Field(ge=500, le=4500)]
    reference_fuel_l: Annotated[float, Field(ge=0, le=200)] = 0
    operating_fluids_kg: Annotated[float, Field(ge=0, le=100)] = 0
    tank_l: Annotated[float, Field(gt=0, le=200)]
    wheel_radius_m: Annotated[float, Field(ge=0.25, le=0.5)]
    cg_height_m: Annotated[float, Field(ge=0.3, le=1.2)] = 0.5
    wheelbase_m: Annotated[float, Field(ge=1.8, le=4)] = 2.6
    drag_area_m2: Annotated[float, Field(ge=0.4, le=3)]
    drive_axle: Literal["front", "rear", "all"]

    def driven_load_n(self, normal_n: Numeric, transfer_n: Numeric) -> Numeric:
        """Vertical load on the driven wheels, given the load moved rearward."""
        if self.drive_axle == "front":
            return normal_n * (1 - self.rear_share) - transfer_n
        if self.drive_axle == "rear":
            return normal_n * self.rear_share + transfer_n
        return normal_n


class Fuel(Input):
    name: Name = "Reference gasoline blend (assumed)"
    density_kg_l: Annotated[float, Field(ge=0.65, le=0.9)] = 0.755
    lower_heating_value_mj_kg: Annotated[float, Field(ge=20, le=50)] = 38.4


class VehicleBase(Input):
    schema_version: Literal[4] = 4
    name: Name
    description: str = Field(default="", max_length=2000)
    engine: Engine
    fuel: Fuel = Field(default_factory=Fuel)
    start_stop: StartStop = Field(default_factory=StartStop)
    sources: str = Field(default="", max_length=20000)

    @model_validator(mode="after")
    def reference_mass(self) -> Self:
        if self.mass_kg(0, 0) <= 0:
            raise ValueError("Reference mass must exceed the fuel mass included in it")
        return self

    def mass_kg(self, fuel_kg: float, payload_kg: float) -> float:
        return (
            self.chassis.reference_mass_kg
            + self.chassis.operating_fluids_kg
            - self.chassis.reference_fuel_l * self.fuel.density_kg_l
            + fuel_kg
            + payload_kg
        )

    def wheel_mass_kg(self) -> float:
        """Translational mass equivalent to all wheels' spin inertia."""
        return self.chassis.wheel_inertia_kg_m2 / self.chassis.wheel_radius_m**2


class Motorcycle(VehicleBase):
    kind: Literal["motorcycle"] = "motorcycle"
    drivetrain: ManualGearbox
    chassis: MotorcycleChassis


class Car(VehicleBase):
    kind: Literal["car"] = "car"
    drivetrain: Gearbox
    chassis: CarChassis


Vehicle = Annotated[Motorcycle | Car, Field(discriminator="kind")]
vehicle_adapter = TypeAdapter(Vehicle)


def parse_vehicle(data: Any) -> Motorcycle | Car:
    """Validate a vehicle profile; its ``kind`` selects the model."""
    return vehicle_adapter.validate_python(data)


class Conditions(Input):
    curvature_per_m: Annotated[float, Field(ge=0, le=1)] | None = None
    elevation_m: Annotated[float, Field(ge=-500, le=5000)] | None = None
    temperature_k: Annotated[float, Field(ge=233.15, le=333.15)] | None = None
    headwind_mps: Annotated[float, Field(ge=-60, le=60)] | None = None
    pressure_pa: Annotated[float, Field(ge=50000, le=110000)] | None = None
    sea_level_pressure_pa: Annotated[float, Field(ge=80000, le=110000)] | None = None


# "before" turns the target off from the previous point (or the route start)
# up to this point; "after" turns it off from this point to the next one (or
# the route end). Blank keeps the usual step: the value holds until the next point.
TargetOff = Literal["before", "after"] | None


def off_field(field: str) -> str:
    """The ``*_off`` field that switches a speed target off around a point."""
    return field.removesuffix("_mps") + "_off"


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
    def __init__(self, route: Route):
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


class Settings(Input):
    objective: Literal["economy", "performance", "balanced"] = "balanced"
    step_min_m: Annotated[float, Field(ge=0.5, le=50, multiple_of=0.5)] = 1
    step_max_m: Annotated[float, Field(ge=2, le=250, multiple_of=0.5)] = 100
    interval_budget: Annotated[int, Field(ge=20, le=20000)] | None = None
    launch_release_time_s: Annotated[float, Field(gt=0, le=10)] | None = None
    launch_max_accel_mps2: Annotated[float, Field(gt=0, le=20)] | None = None
    start_speed_mps: Annotated[float, Field(ge=0, le=80)] = 0
    finish: Literal["rolling", "stop", "start_speed"] = "stop"
    speed_step_mps: Annotated[float, Field(ge=0.1, le=5)] = 0.5
    # Fuel-equivalent cost of each declutch-and-re-engage cycle (effort, wear).
    clutch_penalty_ml: Annotated[float, Field(ge=0, le=50)] = 0.1
    brake_threshold: Fraction | None = None
    corner_threshold: Fraction | None = None
    # Engine-use comfort penalties. High revs are penalized above this share
    # of the redline; wide throttle is penalized below the lugging ceiling,
    # fading to zero at that ceiling, once load exceeds the load threshold.
    high_rpm_threshold: Fraction = 0.85
    # Blank uses the fuel system's lugging ceiling.
    lug_ceiling_fraction: Fraction | None = None
    lug_load_threshold: Fraction = 0.25
    wet_grip_multiplier: Annotated[float, Field(ge=0.2, le=1)] = 0.8
    # Hours for a wet road to dry: grip recovers linearly from the wet
    # multiplier at a rain age of 0 to full dry grip at this age.
    drying_time_hours: Annotated[float, Field(gt=0, le=48)] = 2
    payload_kg: Annotated[float, Field(ge=0, le=600)] = 80
    initial_fuel_l: Annotated[float, Field(gt=0, le=200)] | None = 10
    # Distance driven since a cold start when the route begins. 0 starts with a
    # cold engine, None with a warm one.
    cold_start_m: Annotated[float, Field(ge=0)] | None = None
    use_speed_targets: bool = True
    # Off: the run ignores the route's traffic lights, stop signs and give-way signs.
    use_events: bool = True
    fuel_weight: Fraction = 0.5
    below_weight: Annotated[float, Field(ge=0, le=10000)] = 22
    above_weight: Annotated[float, Field(ge=0, le=10000)] = 55
    reference_weight: Annotated[float, Field(ge=0, le=10000)] = 5
    reference_deadband: Fraction = 0.1
    event_visibility_m: Annotated[float, Field(ge=20, le=1000)] = 100
    signal_bucket_s: Annotated[float, Field(ge=0.25, le=5)] = 1
    stop_deceleration_mps2: Annotated[float, Field(gt=0, le=10)] = 3
    signal_state_limit: Annotated[int, Field(ge=16, le=8192)] = 512
    signal_draws: Annotated[int, Field(ge=100, le=5000)] = 1000
    signal_seed: Annotated[int, Field(ge=0, le=2**32 - 1)] = 0
    traffic_light_cycle_s: Annotated[float, Field(ge=30, le=300)] = 93
    traffic_light_green_share: Annotated[float, Field(gt=0, lt=1)] = 0.43
    traffic_light_wait_s: Annotated[float, Field(ge=0, le=600)] = 25
    stop_sign_wait_s: Annotated[float, Field(ge=0, le=600)] = 3

    @model_validator(mode="after")
    def ordered_steps(self) -> Self:
        if self.step_min_m > self.step_max_m:
            raise ValueError(
                "The minimum distance step must be at most the maximum step"
            )
        return self

    def fuel_in_tank_l(self, vehicle: Vehicle) -> float | None:
        if self.initial_fuel_l is None:
            return None
        return min(self.initial_fuel_l, vehicle.chassis.tank_l)


class Draft(Input):
    route: Route
    vehicle_id: str = "haojue-chopper-road-150"
    settings: Settings = Field(default_factory=Settings)
