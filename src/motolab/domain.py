"""Versioned inputs and route lookup shared by the engine and application."""

from bisect import bisect_right
from dataclasses import dataclass
from math import pi
from typing import Annotated, Literal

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
    "rain_age_hours",
)
Positive = Annotated[float, Field(gt=0)]
Fraction = Annotated[float, Field(ge=0, le=1)]
Name = Annotated[str, Field(min_length=1, max_length=80)]
# Mesh knots closer than this collapse into one station. A sliver interval
# shorter than a millimetre admits no speed transition at all.
KNOT_SLIVER_M = 1e-3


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
    def one_measurement(self):
        if (self.torque_nm is None) == (self.power_w is None):
            raise ValueError("Each crankshaft sample needs either torque_nm or power_w")
        return self

    @property
    def torque(self):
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
    idle_rpm: Annotated[float, Field(ge=400, le=4000)]
    redline_rpm: Annotated[float, Field(gt=400, le=24000)]
    peak_power: CatalogPower | None = None
    peak_torque: CatalogTorque | None = None
    samples: list[TorqueSample] = Field(default_factory=list, max_length=200)
    fuel_system: FuelSystem = Field(default_factory=Carburetor)
    indicated_efficiency: Annotated[float, Field(ge=0.15, le=0.5)] = 0.32
    friction: FrictionMep = Field(default_factory=FrictionMep)
    closed_pumping_mep_bar: Annotated[float, Field(ge=0, le=1.0)] = 0.8
    crank_inertia_kg_m2: Annotated[float, Field(gt=0, le=1)] = 0.006
    # Alternator, ignition and lights drawn from the crankshaft whenever it turns.
    accessory_power_w: Annotated[float, Field(ge=0, le=5000)] = 100


class Drivetrain(Input):
    primary_ratio: Annotated[float, Field(ge=0.1, le=20)]
    final_ratio: Annotated[float, Field(ge=0.1, le=20)]
    gears: list[Annotated[float, Field(ge=0.25, le=10)]] = Field(
        min_length=1, max_length=10
    )
    efficiency: Annotated[float, Field(ge=0.5, le=1)] = 0.91
    shift_time_s: Annotated[float, Field(ge=0.1, le=2)] = 0.35
    click_time_s: Annotated[float, Field(ge=0.05, le=2)] = 0.25
    clutch_capacity_nm: Annotated[float, Field(gt=0, le=3000)] = 16
    # Fixed part of every clutch re-engagement, before the inertia-dependent sync.
    clutch_engage_s: Annotated[float, Field(ge=0, le=1)] = 0.28

    @model_validator(mode="after")
    def descending_gears(self):
        if any(a <= b for a, b in zip(self.gears, self.gears[1:])):
            raise ValueError("Gear ratios must decrease from first to highest gear")
        return self


class ChassisBase(Input):
    """Fields and checks shared by every road vehicle."""

    mass_basis: Literal["running_order", "dry"] = "running_order"
    wheel_inertia_kg_m2: Annotated[float, Field(ge=0, le=10)] = 0.7
    rear_share: Annotated[float, Field(ge=0.1, le=0.9)] = 0.55
    rolling_coefficient: Annotated[float, Field(ge=0.003, le=0.2)]
    grip_coefficient: Annotated[float, Field(ge=0.1, le=1.5)] = 0.75
    brake_limit_mps2: Annotated[float, Field(gt=0, le=15)] = 6

    @model_validator(mode="after")
    def mass_reference(self):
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

    def driven_load_n(self, normal_n, transfer_n):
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

    def driven_load_n(self, normal_n, transfer_n):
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
    schema_version: Literal[3] = 3
    name: Name
    description: str = Field(default="", max_length=2000)
    engine: Engine
    drivetrain: Drivetrain
    fuel: Fuel = Field(default_factory=Fuel)
    start_stop: StartStop = Field(default_factory=StartStop)
    sources: str = Field(default="", max_length=20000)

    @model_validator(mode="after")
    def reference_mass(self):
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
    chassis: MotorcycleChassis


class Car(VehicleBase):
    kind: Literal["car"] = "car"
    chassis: CarChassis


Vehicle = Annotated[Motorcycle | Car, Field(discriminator="kind")]
vehicle_adapter = TypeAdapter(Vehicle)


def parse_vehicle(data) -> Motorcycle | Car:
    """Validate a vehicle profile; its ``kind`` selects the model."""
    return vehicle_adapter.validate_python(data)


class Conditions(Input):
    rain_age_hours: Annotated[float, Field(ge=0, le=168)] | None = None
    curvature_per_m: Annotated[float, Field(ge=0, le=1)] | None = None
    elevation_m: Annotated[float, Field(ge=-500, le=5000)] | None = None
    temperature_k: Annotated[float, Field(ge=233.15, le=333.15)] | None = None
    headwind_mps: Annotated[float, Field(ge=-60, le=60)] | None = None
    pressure_pa: Annotated[float, Field(ge=50000, le=110000)] | None = None
    sea_level_pressure_pa: Annotated[float, Field(ge=80000, le=110000)] | None = None
    min_speed_mps: Annotated[float, Field(ge=0, le=300)] | None = None
    reference_speed_mps: Annotated[float, Field(gt=0, le=300)] | None = None
    max_speed_mps: Annotated[float, Field(gt=0, le=500)] | None = None


class Point(Conditions):
    distance_m: Annotated[float, Field(ge=0)]


class RouteEvent(Input):
    distance_m: Annotated[float, Field(ge=0)]
    kind: Literal["traffic_light", "stop_sign", "give_way", "level_crossing"]
    mode: Literal["probabilistic", "open", "closed"] | None = None
    closed_s: Annotated[float, Field(gt=0, le=600)] | None = None
    open_s: Annotated[float, Field(gt=0, le=600)] | None = None
    amber_s: Annotated[float, Field(ge=0.1, le=60)] | None = None
    countdown: bool = False
    probability_closed: Fraction | None = None
    wait_s: Annotated[float, Field(ge=0, le=3600)] | None = None
    source: str = Field(default="", max_length=100)


class MappedSpeedLimit(Input):
    distance_m: Annotated[float, Field(ge=0)]
    max_speed_mps: Annotated[float, Field(gt=0, le=500)] | None = None
    reverse_max_speed_mps: Annotated[float, Field(gt=0, le=500)] | None = None


class RoadConditionOverride(Input):
    start_m: Annotated[float, Field(ge=0)]
    end_m: Annotated[float, Field(gt=0)]
    condition: Literal["dry", "wet"]


class MinSpeedOverride(Input):
    start_m: Annotated[float, Field(ge=0)]
    end_m: Annotated[float, Field(gt=0)]
    min_speed_mps: Annotated[float, Field(ge=0, le=300)]


class Route(Input):
    schema_version: Literal[1]
    osm_data_status: Literal["live", "cached", "unavailable"] | None = None
    name: Name | None = None
    length_m: Annotated[float, Field(gt=0, le=250000)]
    time_goal_s: Annotated[float, Field(ge=0.06, le=86400)] | None = None
    road_condition: Literal["forecast", "dry", "wet"] = "dry"
    road_condition_overrides: list[RoadConditionOverride] = Field(
        default_factory=list, max_length=200
    )
    # Manual minimum speed on a stretch, in the same style as the wet sections.
    min_speed_overrides: list[MinSpeedOverride] = Field(
        default_factory=list, max_length=200
    )
    defaults: Conditions = Field(default_factory=Conditions)
    points: list[Point] = Field(default_factory=list, max_length=20000)
    # Provenance and geometry from a route provider; the physics ignores them.
    source: str = Field(default="", max_length=500)
    track: list[tuple[float, float, float]] = Field(
        default_factory=list, max_length=20000
    )  # (distance_m, latitude_deg, longitude_deg)
    events: list[RouteEvent] = Field(default_factory=list, max_length=20000)
    # Share of a mapped speed limit used as the minimum speed, chosen at import.
    min_speed_fraction: Fraction = 0.5
    speed_limits: list[MappedSpeedLimit] = Field(default_factory=list, max_length=20000)

    @model_validator(mode="after")
    def check_path(self):
        self.road_condition_overrides.sort(key=lambda section: section.start_m)
        previous_end = 0.0
        for section in self.road_condition_overrides:
            if not previous_end <= section.start_m < section.end_m <= self.length_m:
                raise ValueError(
                    "Road condition sections must be within the route and cannot overlap"
                )
            previous_end = section.end_m
        self.min_speed_overrides.sort(key=lambda section: section.start_m)
        previous_end = 0.0
        for section in self.min_speed_overrides:
            if not previous_end <= section.start_m < section.end_m <= self.length_m:
                raise ValueError(
                    "Minimum-speed sections must be within the route and cannot overlap"
                )
            previous_end = section.end_m
        limits = [entry.distance_m for entry in self.speed_limits]
        if limits and (
            limits[0] != 0
            or limits[-1] >= self.length_m
            or any(left >= right for left, right in zip(limits, limits[1:]))
        ):
            raise ValueError(
                "Mapped speed limits must start at zero and increase within the route"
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
            event.distance_m in (0, self.length_m)
            and (
                event.kind == "stop_sign"
                or event.kind == "traffic_light"
                and event.mode != "open"
            )
            for event in self.events
        ):
            raise ValueError(
                "A stop sign or light that can close must be inside the route, "
                "with distance to approach it and continue after the wait."
            )
        distances = sorted(event.distance_m for event in self.events)
        if any(right - left < 5 for left, right in zip(distances, distances[1:])):
            raise ValueError("Route events must be at least 5 m apart")
        return self


@dataclass(frozen=True, slots=True)
class LocalRoad:
    elevation_m: float
    temperature_k: float
    headwind_mps: float
    pressure_pa: float | None
    grade_sin: float
    band: tuple[float, float, float] | None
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


class RouteLookup:
    def __init__(self, route: Route):
        self.length = route.length_m
        self.min_speed_fraction = route.min_speed_fraction
        self.min_speed_overrides = route.min_speed_overrides
        self.min_speed_starts = [
            section.start_m for section in self.min_speed_overrides
        ]
        self.series = {}
        self.knots = []
        self.mapped_limits = (
            Series({item.distance_m: item.max_speed_mps for item in route.speed_limits})
            if route.speed_limits
            else None
        )
        defaults = {
            "elevation_m": 0.0,
            "temperature_k": 293.15,
            "headwind_mps": 0.0,
            "curvature_per_m": 0.0,
        }
        if any(point.rain_age_hours is not None for point in route.points):
            defaults["rain_age_hours"] = 168.0
        authored = route.defaults.model_dump(exclude_none=True)
        values = {field: {} for field in ENV_FIELDS + SPEED_FIELDS}
        for point in route.points:
            for key, value in point.model_dump(
                exclude_none=True, exclude={"distance_m"}
            ).items():
                values[key][point.distance_m] = value
        for field, points in values.items():
            if field in SPEED_FIELDS:
                if field in authored:
                    points.setdefault(0.0, authored[field])
                if points and 0.0 not in points:
                    raise ValueError(f"Provide a starting value or default for {field}")
                if not points:
                    continue
            else:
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
        speed_fields = [field for field in SPEED_FIELDS if field in self.series]
        if self.mapped_limits is None and speed_fields and len(speed_fields) != 3:
            raise ValueError(
                "The optional speed profile needs minimum, average, and maximum"
            )
        self.has_speed = "reference_speed_mps" in speed_fields
        if self.has_speed and self.mapped_limits is None:
            for distance in sorted(
                {x for field in SPEED_FIELDS for x in self.series[field].x}
            ):
                minimum, _, maximum = self.authored_band_at(distance)
                if not minimum < maximum:
                    raise ValueError(
                        f"Speed limits must satisfy min < max at {distance:g} m"
                    )
        self.events = route.events
        self.road_condition = route.road_condition
        self.road_condition_overrides = route.road_condition_overrides
        self.condition_starts = [
            section.start_m for section in self.road_condition_overrides
        ]
        self.condition_knots = (
            set(self.series["rain_age_hours"].x)
            if "rain_age_hours" in self.series
            else set()
        )
        self.condition_knots.update(
            distance
            for section in self.road_condition_overrides
            for distance in (section.start_m, section.end_m)
        )
        self.speed_knots = {x for field in speed_fields for x in self.series[field].x}
        if self.mapped_limits is not None:
            self.speed_knots.update(self.mapped_limits.x)
        self.speed_knots.update(
            x
            for section in self.min_speed_overrides
            for x in (section.start_m, section.end_m)
        )
        # An event distance is rounded to 6 decimals but a limit change is not,
        # so one OSM node can leave two knots 2e-7 m apart. A sliver interval
        # that short admits no speed transition, so knots closer than
        # KNOT_SLIVER_M collapse into one station. An event and the route end
        # keep their exact positions; the neighbouring knot is dropped. Two
        # events are never this close (the route requires 5 m between events),
        # and both would be kept rather than silently moving a stop.
        pinned = {
            event.distance_m
            for event in self.events
            if event.distance_m > 0
            and (
                event.kind == "stop_sign"
                or event.kind == "traffic_light"
                and (event.mode or "probabilistic") != "open"
            )
        } | {self.length}
        self.knots = []
        for knot in sorted(
            {x for series in self.series.values() for x in series.x if x > 0}
            | {x for x in self.speed_knots if x > 0}
            | {x for x in self.condition_knots if x > 0}
            | pinned
        ):
            if not self.knots or knot - self.knots[-1] >= KNOT_SLIVER_M:
                self.knots.append(knot)
            elif knot in pinned:
                # The pinned knot keeps its exact station; a pinned neighbour
                # this close cannot be collapsed, so both stay.
                if self.knots[-1] not in pinned:
                    self.knots[-1] = knot
                else:
                    self.knots.append(knot)

    def wet_at(self, distance: float, lookback: float) -> bool:
        index = bisect_right(self.condition_starts, distance) - 1
        if index >= 0:
            section = self.road_condition_overrides[index]
            if distance < section.end_m:
                return section.condition == "wet"
        rain = self.series.get("rain_age_hours")
        return self.road_condition == "wet" or (
            self.road_condition == "forecast"
            and rain is not None
            and rain.at(distance, linear=False)[0] <= lookback
        )

    def authored_band_at(self, distance: float):
        if self.mapped_limits is not None:
            maximum = self.mapped_limits.at(distance, linear=False)[0]
            reference = self.series.get("reference_speed_mps")
            return (
                None if maximum is None else maximum * self.min_speed_fraction,
                reference.at(distance, linear=False)[0] if reference else None,
                maximum,
            )
        return tuple(
            self.series[field].at(distance, linear=False)[0] for field in SPEED_FIELDS
        )

    def min_speed_at(self, distance: float):
        """The manual minimum-speed section covering a distance, if any."""
        index = bisect_right(self.min_speed_starts, distance) - 1
        if index >= 0 and distance < self.min_speed_overrides[index].end_m:
            return self.min_speed_overrides[index].min_speed_mps
        return None

    def band_at(self, distance: float):
        """Effective (min, average, max) speeds at a distance.

        Manually authored bands stretch to include the traffic pace. Mapped
        limits stay fixed, and the tracking target uses the nearest bound if
        the recorded pace falls outside them. A minimum-speed section replaces
        the minimum, capped at the band's maximum.
        """
        if not self.has_speed:
            return None
        minimum, average, maximum = self.authored_band_at(distance)
        if self.mapped_limits is not None:
            if maximum is None:
                minimum, average, maximum = 0.0, average, float("inf")
            else:
                minimum, average, maximum = (
                    minimum,
                    max(minimum, min(average, maximum)),
                    maximum,
                )
        else:
            minimum, average, maximum = (
                min(minimum, average),
                average,
                max(maximum, average),
            )
        section = self.min_speed_at(distance)
        if section is not None:
            minimum = min(section, maximum)
            average = max(minimum, average)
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
    rain_lookback_hours: Annotated[float, Field(ge=0, le=6)] = 1
    # Continuous speeds for the graph's gear sequence: automatic when a long
    # route needs a coarser speed grid, always, or never.
    continuous_speeds: Literal["auto", "on", "off"] = "auto"
    payload_kg: Annotated[float, Field(ge=0, le=600)] = 80
    initial_fuel_l: Annotated[float, Field(gt=0, le=80)] | None = 10
    use_speed_targets: bool = True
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
    traffic_light_closed_s: Annotated[float, Field(gt=0, le=600)] = 50
    traffic_light_open_s: Annotated[float, Field(gt=0, le=600)] = 40
    traffic_light_probability_closed: Fraction = 0.56
    traffic_light_wait_s: Annotated[float, Field(ge=0, le=600)] = 25
    stop_sign_wait_s: Annotated[float, Field(ge=0, le=600)] = 3

    @model_validator(mode="after")
    def ordered_steps(self):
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
