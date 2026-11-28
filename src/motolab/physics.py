"""Warm carbureted-engine and longitudinal point-mass models."""

from bisect import bisect_right
from dataclasses import dataclass, field
from math import sqrt

from .domain import POWER_UNITS, RPM_TO_RAD_S, TORQUE_UNITS, Engine, LocalRoad, Vehicle

G = 9.80665
AIR_REFERENCE = 101325 / (287.05 * 288.15)
CURVE_METHOD = "bounded-linear-v1"


def clamp(value: float, lower: float, upper: float) -> float:
    return min(max(value, lower), upper)


@dataclass(frozen=True, slots=True)
class CurvePoint:
    rpm: float
    torque_nm: float
    source: str


@dataclass(frozen=True, slots=True)
class TorqueCurve:
    points: tuple[CurvePoint, ...]
    max_torque_nm: float
    max_power_w: float
    method: str = CURVE_METHOD
    rpms: tuple[float, ...] = field(init=False, repr=False)

    def __post_init__(self):
        object.__setattr__(self, "rpms", tuple(point.rpm for point in self.points))

    def at(self, rpm: float) -> float:
        rpm = clamp(rpm, self.rpms[0], self.rpms[-1])
        index = min(bisect_right(self.rpms, rpm) - 1, len(self.points) - 2)
        left, right = self.points[index : index + 2]
        fraction = (rpm - left.rpm) / (right.rpm - left.rpm)
        torque = left.torque_nm + fraction * (right.torque_nm - left.torque_nm)
        return min(torque, self.max_torque_nm, self.max_power_w / (rpm * RPM_TO_RAD_S))


def estimate_curve(engine: Engine) -> TorqueCurve:
    if engine.redline_rpm <= engine.idle_rpm:
        raise ValueError("Maximum RPM must exceed idle RPM")
    power, peak = engine.peak_power, engine.peak_torque
    if (power is None) != (peak is None):
        raise ValueError(
            "Enter both catalog peaks or a full-range crankshaft sample series"
        )
    points = {}

    def add(rpm, torque, source):
        if not engine.idle_rpm <= rpm <= engine.redline_rpm:
            raise ValueError(
                f"Crankshaft sample at {rpm:g} RPM is outside the operating range"
            )
        if rpm in points:
            if abs(torque / points[rpm].torque_nm - 1) > 0.01:
                raise ValueError(f"Conflicting crankshaft samples at {rpm:g} RPM")
            return
        points[rpm] = CurvePoint(rpm, torque, source)

    if peak and power:
        catalog_power = power.value * POWER_UNITS[power.unit]
        catalog_torque = peak.value * TORQUE_UNITS[peak.unit]
        at_peak_power = catalog_power / (power.rpm * RPM_TO_RAD_S)
        add(peak.rpm, catalog_torque, "catalog torque")
        add(power.rpm, at_peak_power, "catalog power")
    for sample in engine.samples:
        add(sample.rpm, sample.torque, "supplied crankshaft sample")
    if peak and power:
        for point in points.values():
            if point.torque_nm > catalog_torque * 1.01 or (
                point.torque_nm * point.rpm * RPM_TO_RAD_S > catalog_power * 1.01
            ):
                raise ValueError(
                    f"Crankshaft data at {point.rpm:g} RPM exceeds a catalog peak"
                )
        add_if_missing = (
            (engine.idle_rpm, 0.55 * catalog_torque),
            (
                engine.redline_rpm,
                min(
                    0.68 * catalog_torque,
                    0.86 * catalog_power / (engine.redline_rpm * RPM_TO_RAD_S),
                ),
            ),
        )
        for rpm, torque in add_if_missing:
            points.setdefault(rpm, CurvePoint(rpm, torque, "inferred"))
    elif engine.idle_rpm not in points or engine.redline_rpm not in points:
        raise ValueError(
            "A sample-only curve needs measurements at idle RPM and maximum RPM"
        )
    ordered = tuple(points[rpm] for rpm in sorted(points))
    max_torque = max(point.torque_nm for point in ordered)
    max_power = max(point.torque_nm * point.rpm * RPM_TO_RAD_S for point in ordered)
    if not peak:
        # Linear torque makes power quadratic. Preserve its interior peak for sample-only maps.
        for a, b in zip(ordered, ordered[1:]):
            slope = (b.torque_nm - a.torque_nm) / (b.rpm - a.rpm)
            if slope < 0:
                apex = clamp((a.rpm - a.torque_nm / slope) / 2, a.rpm, b.rpm)
                power_at_apex = (
                    apex * (a.torque_nm + slope * (apex - a.rpm)) * RPM_TO_RAD_S
                )
                max_power = max(max_power, power_at_apex)
    return TorqueCurve(ordered, max_torque, max_power)


@dataclass(frozen=True, slots=True)
class Loads:
    density: float
    aero_n: float
    rolling_n: float
    grade_n: float
    normal_n: float

    @property
    def total(self):
        return self.aero_n + self.rolling_n + self.grade_n


def road_loads(road: LocalRoad, vehicle: Vehicle, speed: float, mass: float) -> Loads:
    pressure = road.pressure_pa
    if pressure is None:
        pressure = 101325 * (1 - 0.0065 * road.elevation_m / 288.15) ** 5.25588
    density = pressure / (287.05 * road.temperature_k)
    relative = speed + road.headwind_mps
    normal = mass * G * sqrt(1 - road.grade_sin**2)
    return Loads(
        density,
        0.5 * density * vehicle.chassis.drag_area_m2 * relative * abs(relative),
        vehicle.chassis.rolling_coefficient * normal,
        mass * G * road.grade_sin,
        normal,
    )


@dataclass(frozen=True, slots=True)
class EngineOutput:
    torque_nm: float
    power_w: float
    fuel_kg_s: float


def powered_fuel_flow(engine, rpm, load, positive_power_w, idle_flow):
    bsfc = engine.base_bsfc_g_kwh * (
        1 + 0.55 * (load - 0.65) ** 2 + 0.45 * (rpm / engine.redline_rpm - 0.63) ** 2
    )
    return idle_flow + positive_power_w * bsfc / 3.6e9


def engine_output(
    engine: Engine,
    curve: TorqueCurve,
    rpm: float,
    throttle: float,
    density: float,
    *,
    coupled: bool,
    running: bool = True,
) -> EngineOutput:
    if not running:
        return EngineOutput(0, 0, 0)
    rpm = max(engine.idle_rpm, rpm) if coupled else engine.idle_rpm
    air = density / AIR_REFERENCE
    idle_flow = (
        engine.idle_fuel_gps
        / 1000
        * air
        * (1 + 0.55 * max(0, rpm / engine.idle_rpm - 1))
    )
    if not coupled:
        # Unloaded, governed idle during declutching and shift.
        return EngineOutput(0, 0, idle_flow)
    load = throttle**1.35 if rpm <= engine.redline_rpm else 0
    drag = engine.overrun_torque_nm * clamp(
        (rpm - engine.idle_rpm) / (0.4 * engine.redline_rpm), 0, 1
    )
    torque = (curve.at(rpm) * load - drag * (1 - load)) * air
    power = torque * rpm * RPM_TO_RAD_S
    return EngineOutput(
        torque, power, powered_fuel_flow(engine, rpm, load, max(0, power), idle_flow)
    )


def overall_ratios(vehicle: Vehicle) -> tuple[float, ...]:
    drive = vehicle.drivetrain
    return tuple(drive.primary_ratio * gear * drive.final_ratio for gear in drive.gears)


def rpm_per_mps(vehicle: Vehicle) -> tuple[float, ...]:
    return tuple(
        ratio / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S)
        for ratio in overall_ratios(vehicle)
    )
