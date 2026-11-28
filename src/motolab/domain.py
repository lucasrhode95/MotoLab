"""Versioned inputs and route lookup shared by the engine and application."""

from bisect import bisect_right
from dataclasses import dataclass
from math import ceil, floor, pi
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

RPM_TO_RAD_S = 2 * pi / 60
POWER_UNITS = {"cv": 735.49875, "kW": 1000.0, "hp": 745.699872}
TORQUE_UNITS = {"kgf_m": 9.80665, "Nm": 1.0}
SPEED_FIELDS = ("min_speed_mps", "reference_speed_mps", "max_speed_mps")
ENV_FIELDS = ("elevation_m", "temperature_k", "headwind_mps", "pressure_pa")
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


class FuelInjection(Input):
    """Closed-loop metering with altitude compensation and overrun fuel cut-off."""

    kind: Literal["injection"] = "injection"
    part_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    idle_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    full_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.10
    fuel_cut_rpm: Annotated[float, Field(ge=0, le=24000)] | None = 2000


FuelSystem = Annotated[Carburetor | FuelInjection, Field(discriminator="kind")]


class FrictionMep(Input):
    """Mechanical friction mean effective pressure, a + b·krpm + c·krpm², in bar."""

    constant_bar: Annotated[float, Field(ge=0, le=5)] = 0.6
    per_krpm_bar: Annotated[float, Field(ge=0, le=1)] = 0.10
    per_krpm2_bar: Annotated[float, Field(ge=0, le=0.2)] = 0.012


class Engine(Input):
    displacement_cc: Annotated[float, Field(ge=20, le=3000)]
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

    @model_validator(mode="after")
    def descending_gears(self):
        if any(a <= b for a, b in zip(self.gears, self.gears[1:])):
            raise ValueError("Gear ratios must decrease from first to highest gear")
        return self


class Chassis(Input):
    reference_mass_kg: Annotated[float, Field(ge=20, le=1000)]
    mass_basis: Literal["running_order", "dry"] = "running_order"
    reference_fuel_l: Annotated[float, Field(ge=0, le=80)] = 0
    operating_fluids_kg: Annotated[float, Field(ge=0, le=20)] = 0
    tank_l: Annotated[float, Field(gt=0, le=80)]
    wheel_inertia_kg_m2: Annotated[float, Field(ge=0, le=10)] = 0.7
    wheel_radius_m: Annotated[float, Field(ge=0.12, le=0.6)]
    drag_area_m2: Annotated[float, Field(ge=0.1, le=2)]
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


class Fuel(Input):
    name: Name = "Reference gasoline blend (assumed)"
    density_kg_l: Annotated[float, Field(ge=0.65, le=0.9)] = 0.755
    lower_heating_value_mj_kg: Annotated[float, Field(ge=20, le=50)] = 38.4


class Provenance(Input):
    kind: Literal[
        "manufacturer", "literature", "community", "estimated", "measured", "calibrated"
    ]
    reference: str = Field(default="", max_length=500)
    note: str = Field(default="", max_length=1000)


def migrate_vehicle(data):
    """Upgrade a schema 1 profile, whose fuel map used three empirical constants."""
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        return data
    data = {**data, "schema_version": 2}
    engine = {
        key: value
        for key, value in data.get("engine", {}).items()
        if key not in ("idle_fuel_gps", "base_bsfc_g_kwh", "overrun_torque_nm")
    }
    if "displacement_cc" not in engine:
        torque = engine.get("peak_torque")
        peak = (
            torque["value"] * TORQUE_UNITS[torque["unit"]]
            if torque
            else max(
                (
                    TorqueSample.model_validate(sample).torque
                    for sample in engine.get("samples", [])
                ),
                default=10,
            )
        )
        # A small two-valve engine reaches about 9.5 bar BMEP at peak torque.
        engine["displacement_cc"] = round(4 * pi * peak / 9.5e5 * 1e6, 1)
    data["engine"] = engine
    return data


class Vehicle(Input):
    schema_version: Literal[2] = 2
    name: Name
    market: str = ""
    engine: Engine
    drivetrain: Drivetrain
    chassis: Chassis
    fuel: Fuel = Field(default_factory=Fuel)
    provenance: dict[str, Provenance] = Field(default_factory=dict)

    @model_validator(mode="before")
    @classmethod
    def upgrade(cls, data):
        return migrate_vehicle(data)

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
        """Translational mass equivalent to both wheels' spin inertia."""
        return self.chassis.wheel_inertia_kg_m2 / self.chassis.wheel_radius_m**2


class Conditions(Input):
    elevation_m: Annotated[float, Field(ge=-500, le=5000)] | None = None
    temperature_k: Annotated[float, Field(ge=233.15, le=333.15)] | None = None
    headwind_mps: Annotated[float, Field(ge=-60, le=60)] | None = None
    pressure_pa: Annotated[float, Field(ge=50000, le=110000)] | None = None
    min_speed_mps: Annotated[float, Field(ge=0, le=300)] | None = None
    reference_speed_mps: Annotated[float, Field(gt=0, le=300)] | None = None
    max_speed_mps: Annotated[float, Field(gt=0, le=500)] | None = None


class Point(Conditions):
    distance_m: Annotated[float, Field(ge=0)]


class Route(Input):
    schema_version: Literal[1]
    name: Name
    length_m: Annotated[float, Field(gt=0, le=250000)]
    time_goal_s: Annotated[float, Field(ge=0.06, le=86400)] | None = None
    defaults: Conditions = Field(default_factory=Conditions)
    points: list[Point] = Field(default_factory=list, max_length=20000)
    # Provenance and geometry from a route provider; the physics ignores them.
    source: str = Field(default="", max_length=500)
    track: list[tuple[float, float, float]] = Field(
        default_factory=list, max_length=20000
    )  # (distance_m, latitude_deg, longitude_deg)

    @model_validator(mode="after")
    def check_path(self):
        distances = [p.distance_m for p in self.points]
        if any(a >= b for a, b in zip(distances, distances[1:])) or (
            distances and distances[-1] > self.length_m
        ):
            raise ValueError("Route point distances must increase within the route")
        RouteLookup(self)
        return self


@dataclass(frozen=True, slots=True)
class LocalRoad:
    elevation_m: float
    temperature_k: float
    headwind_mps: float
    pressure_pa: float | None
    grade_sin: float
    band: tuple[float, float, float] | None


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
        self.series = {}
        self.knots = []
        defaults = {"elevation_m": 0.0, "temperature_k": 293.15, "headwind_mps": 0.0}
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
        if speed_fields and len(speed_fields) != 3:
            raise ValueError(
                "The optional speed profile needs minimum, average, and maximum"
            )
        self.has_speed = bool(speed_fields)
        if self.has_speed:
            for distance in sorted(
                {x for field in SPEED_FIELDS for x in self.series[field].x}
            ):
                minimum, _, maximum = self.authored_band_at(distance)
                if not minimum < maximum:
                    raise ValueError(
                        f"Speed limits must satisfy min < max at {distance:g} m"
                    )
        self.knots = sorted(
            {x for series in self.series.values() for x in series.x if x > 0}
            | {self.length}
        )

    def authored_band_at(self, distance: float):
        return tuple(
            self.series[field].at(distance, linear=False)[0] for field in SPEED_FIELDS
        )

    def band_at(self, distance: float):
        """Effective (min, average, max) speeds at a distance.

        Traffic sets the pace: an average outside the authored limits, such as
        a jam below the minimum or flow above the limit, stretches the band to
        include it, so riding with traffic carries no band penalty.
        """
        if not self.has_speed:
            return None
        minimum, average, maximum = self.authored_band_at(distance)
        return min(minimum, average), average, max(maximum, average)

    def at(self, distance_m: float) -> LocalRoad:
        if not 0 <= distance_m <= self.length:
            raise ValueError("Distance is outside the route")
        elevation, slope = self.series["elevation_m"].at(distance_m)
        return LocalRoad(
            elevation,
            self.series["temperature_k"].at(distance_m)[0],
            self.series["headwind_mps"].at(distance_m)[0],
            self.series["pressure_pa"].at(distance_m)[0]
            if "pressure_pa" in self.series
            else None,
            slope,
            self.band_at(distance_m),
        )


class Settings(Input):
    objective: Literal["economy", "performance", "balanced"] = "balanced"
    step_m: Annotated[int, Field(ge=5, le=250)] = 25
    placement: Literal["nearest", "previous", "next"] = "nearest"
    start_speed_mps: Annotated[float, Field(ge=0, le=80)] = 0
    finish: Literal["rolling", "stop", "start_speed"] = "rolling"
    max_time_s: Annotated[float, Field(ge=1, le=86400)] | None = None
    speed_step_mps: Annotated[float, Field(ge=0.1, le=5)] = 0.5
    # Fuel-equivalent cost of each declutch-and-re-engage cycle (effort, wear).
    clutch_penalty_ml: Annotated[float, Field(ge=0, le=50)] = 0
    # Continuous speeds for the graph's gear sequence: automatic when a long
    # route needs a coarser speed grid, always, or never.
    continuous_speeds: Literal["auto", "on", "off"] = "auto"
    payload_kg: Annotated[float, Field(ge=0, le=350)] = 80
    initial_fuel_l: Annotated[float, Field(gt=0, le=80)] = 4
    use_route_targets: bool = True
    fuel_weight: Fraction = 0.5
    below_weight: Annotated[float, Field(ge=0, le=10000)] = 22
    above_weight: Annotated[float, Field(ge=0, le=10000)] = 55
    reference_weight: Annotated[float, Field(ge=0, le=10000)] = 5

    def active_time_goal(self, route: Route) -> float | None:
        return (
            route.time_goal_s
            if self.use_route_targets and self.objective == "economy"
            else None
        )


class Draft(Input):
    route: Route
    vehicle_id: str = "haojue-chopper-road-150"
    settings: Settings = Field(default_factory=Settings)


def normalize_route(route: Route, settings: Settings) -> Route:
    step = settings.step_m
    if ceil(route.length_m / step) > 20000:
        raise ValueError(
            "Route exceeds 20,000 planning intervals. Increase the distance step or shorten the route."
        )
    points = {}
    for point in route.points:
        original = point.distance_m
        if original in (0, route.length_m):
            station = original
        else:
            previous = floor(original / step) * step
            following = min(ceil(original / step) * step, route.length_m)
            match settings.placement:
                case "previous":
                    station = previous
                case "next":
                    station = following
                case _:
                    station = (
                        following
                        if following - original <= original - previous
                        else previous
                    )
        destination = points.setdefault(station, {"distance_m": station})
        for field, value in point.model_dump(
            exclude_none=True, exclude={"distance_m"}
        ).items():
            if field in destination and destination[field] != value:
                raise ValueError(
                    f"Conflicting {field} samples snap to {station:g} m. Adjust the points or distance step."
                )
            destination[field] = value
    normalized = route.model_dump(exclude_none=True)
    normalized["points"] = list(points.values())
    return Route.model_validate(normalized)
