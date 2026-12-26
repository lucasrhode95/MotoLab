"""Warm engine, fuel-system and longitudinal road-load models."""

from dataclasses import dataclass
from math import pi, sqrt
from typing import Any

import numpy as np

from .domain import (
    POWER_UNITS,
    RPM_TO_RAD_S,
    TORQUE_UNITS,
    CarChassis,
    Engine,
    Fuel,
    FuelInjection,
    Gearing,
    LocalRoad,
    MotorcycleChassis,
    Numeric,
    Vehicle,
)

G = 9.80665
AIR_REFERENCE = 101325 / (287.05 * 288.15)
CURVE_METHOD = "catalog-parabola-v1"
CURVE_POINTS = 24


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

    def at(self, rpm: Numeric) -> Numeric:
        """Full-load torque, held at the end values outside the curve."""
        rpms, torques = zip(*((point.rpm, point.torque_nm) for point in self.points))
        rpm = np.clip(rpm, rpms[0], rpms[-1])
        return np.minimum(
            np.minimum(np.interp(rpm, rpms, torques), self.max_torque_nm),
            self.max_power_w / (rpm * RPM_TO_RAD_S),
        )


def _below_peak_power(
    rpm: float, engine: Engine, peak_rpm: float, peak_torque: float, torque: float
) -> float:
    """Full-load torque between idle and peak power, from the catalog peaks.

    A parabola with its top at peak torque passes through the torque at peak
    power. Far below its peak a tuned engine holds up better than that, so the
    curve stays above a line from 60% of the peak torque at idle. A 2.5 L engine
    that EPA measured (SAE 2015-01-1140, Fig. 4 and 15) follows the higher of
    the two within 10%.
    """
    parabola = peak_torque
    if engine.peak_power.rpm > peak_rpm:
        away = (rpm - peak_rpm) / (engine.peak_power.rpm - peak_rpm)
        parabola -= (peak_torque - torque) * away**2
    if rpm >= peak_rpm:
        return parabola
    line = peak_torque * (
        1 - 0.4 * (peak_rpm - rpm) / max(peak_rpm - engine.idle_rpm, 1)
    )
    return max(parabola, line)


def estimate_curve(engine: Engine) -> TorqueCurve:
    if engine.redline_rpm <= engine.idle_rpm:
        raise ValueError("Maximum RPM must exceed idle RPM")
    power, peak = engine.peak_power, engine.peak_torque
    if (power is None) != (peak is None):
        raise ValueError(
            "Enter both catalog peaks or a full-range crankshaft sample series"
        )
    points = {}

    def add(rpm: float, torque: float, source: str) -> None:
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
        points.setdefault(
            engine.redline_rpm,
            CurvePoint(
                engine.redline_rpm,
                min(
                    0.68 * catalog_torque,
                    0.86 * catalog_power / (engine.redline_rpm * RPM_TO_RAD_S),
                ),
                "inferred",
            ),
        )
        # Samples replace the estimate over the range they cover.
        measured = [sample.rpm for sample in engine.samples]
        for rpm in np.linspace(engine.idle_rpm, power.rpm, CURVE_POINTS):
            if not measured or not min(measured) <= rpm <= max(measured):
                torque = min(
                    _below_peak_power(
                        float(rpm), engine, peak.rpm, catalog_torque, at_peak_power
                    ),
                    catalog_power / (rpm * RPM_TO_RAD_S),
                )
                points.setdefault(
                    float(rpm), CurvePoint(float(rpm), torque, "inferred")
                )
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


def drive_limits(
    chassis: MotorcycleChassis | CarChassis,
    normal_n: Numeric,
    grade_n: Numeric,
    mass: float,
    acceleration: Numeric,
) -> tuple[Numeric, Numeric]:
    """Traction of the driven wheels and the remaining front normal force, in newtons."""
    transfer = (
        (mass * acceleration + grade_n) * chassis.cg_height_m / chassis.wheelbase_m
    )
    driven = np.clip(chassis.driven_load_n(normal_n, transfer), 0, normal_n)
    front = normal_n * (1 - chassis.rear_share) - transfer
    return chassis.grip_coefficient * driven, front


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


def indicated_efficiency(engine: Engine) -> float:
    """Share of the fuel's energy that reaches the pistons, before friction.

    The first factor is the ideal fuel-air cycle at this compression. The
    second is the heat lost to the walls, which weighs more in a small cylinder
    because it has more wall for its volume. The 0.17 fits EPA's measured fuel
    map of a 2.5 L engine (SAE 2015-01-1140, Fig. 10), which the model then
    follows within 4% on average.
    """
    if engine.indicated_efficiency is not None:
        return engine.indicated_efficiency
    litres = engine.displacement_cc / engine.cylinders / 1000
    walls = 0.17 * (0.5 / litres) ** (1 / 3)
    return (1 - engine.compression_ratio**-0.27) * (1 - walls)


def cold_engine_excess(distance_m: float, temperature_k: float) -> float:
    """Extra share of fuel burned at a distance from a cold start.

    The EMEP/EEA guidebook (COPERT, 1.A.3.b) says how much more a cold petrol
    car burns, and which share of a trip of ``km`` counts as cold:

        ratio = 1.47 - 0.009 t
        share = 0.6474 - 0.02545 km - (0.00974 - 0.000385 km) t

    with ``t`` the air temperature from -10 to 30 °C. The slope of ``km · share``
    is the coldness at one point of the road. It reaches zero near 12.7 km.
    """
    celsius = clamp(temperature_k - 273.15, -10, 30)
    km = distance_m / 1000
    coldness = 0.6474 - 0.0509 * km - (0.00974 - 0.00077 * km) * celsius
    return (0.47 - 0.009 * celsius) * max(0.0, coldness)


def gearbox_drag(drivetrain: Gearing, rpm: Numeric) -> Numeric:
    """Torque lost at the gearbox input whatever the load, in newton metres."""
    return drivetrain.drag_nm + drivetrain.drag_nm_per_krpm * rpm / 1000


class EngineModel:
    """Warm four-stroke engine shared by every fuel system.

    Brake mean effective pressure follows a Willans-type balance with the
    trapped air charge ``x`` (1 at full load):

        bmep = x · imep_full(rpm, air) − fmep(rpm) − pmep_closed · (1 − x)

    Fuel burns at a constant gross indicated efficiency, multiplied by the
    fuel system's equivalence ratio. A closed throttle passes the idle air
    charge; a carburetor keeps burning it, while fuel injection can cut fuel.
    Arrays broadcast throughout.
    """

    def __init__(self, engine: Engine, curve: TorqueCurve, fuel: Fuel):
        self.engine, self.curve = engine, curve
        self.system = engine.fuel_system
        self.injected = isinstance(self.system, FuelInjection)
        # Injection cuts the fuel on a closed throttle above this speed, if at all.
        self.fuel_cut_rpm = self.system.fuel_cut_rpm if self.injected else None
        self.mep_to_torque = engine.displacement_cc * 1e-6 / (4 * pi)
        self.pumping = engine.closed_pumping_mep_bar * 1e5
        self.energy = (
            indicated_efficiency(engine) * fuel.lower_heating_value_mj_kg * 1e6
        )
        self.idle_losses = self.fmep(engine.idle_rpm) + self.pumping
        self.idle_imep = self._full_imep(
            engine.idle_rpm, AIR_REFERENCE, self.fmep(engine.idle_rpm)
        )
        if not 0 < self._idle_charge(AIR_REFERENCE) < 1:
            raise ValueError(
                "Engine friction and pumping exceed the full-load torque at idle"
            )

    def fmep(self, rpm: Numeric) -> Numeric:
        """Mechanical friction plus the accessory drive, as a mean effective pressure."""
        friction = self.engine.friction
        rpm = np.asarray(rpm)
        krpm = rpm / 1000
        accessory = self.engine.accessory_power_w / (
            np.maximum(rpm, 1.0) * RPM_TO_RAD_S * self.mep_to_torque
        )
        return accessory + 1e5 * (
            friction.constant_bar
            + friction.per_krpm_bar * krpm
            + friction.per_krpm2_bar * krpm**2
        )

    def _full_imep(self, rpm: Numeric, density: Numeric, friction: Numeric) -> Numeric:
        """Gross indicated MEP with a full air charge at this density."""
        reference = self.curve.at(rpm) / self.mep_to_torque + friction
        return reference * np.asarray(density) / AIR_REFERENCE

    def torque(self, charge: Numeric, rpm: Numeric, density: Numeric) -> Numeric:
        friction = self.fmep(rpm)
        return self._shaft(charge, self._full_imep(rpm, density, friction), friction)

    def _shaft(self, charge: Numeric, imep: Numeric, friction: Numeric) -> Numeric:
        bmep = charge * imep - friction - self.pumping * (1 - charge)
        return bmep * self.mep_to_torque

    def _idle_charge(self, density: Numeric) -> Numeric:
        """Air charge that holds idle speed with no brake load."""
        imep = self.idle_imep * np.asarray(density) / AIR_REFERENCE
        return self.idle_losses / (imep + self.pumping)

    def _closed_charge(self, rpm: Numeric, density: Numeric, imep: Numeric) -> Numeric:
        """Choked flow past a closed throttle keeps the idle air mass rate."""
        idle = self.engine.idle_rpm
        charge = self._idle_charge(density)
        idle_air = charge * self.idle_imep * np.asarray(density) / AIR_REFERENCE * idle
        return np.where(np.asarray(rpm) <= idle, charge, idle_air / (imep * rpm))

    def _equivalence(
        self, charge: Numeric, closed: Numeric, density: Numeric
    ) -> Numeric:
        system = self.system
        idle_weight = np.clip(1 - (charge - closed) / 0.2, 0, 1)
        full_weight = np.clip((charge - 0.8) / 0.2, 0, 1) ** 2
        ratio = (
            system.part_load_equivalence
            + (system.idle_equivalence - system.part_load_equivalence) * idle_weight
            + (system.full_load_equivalence - system.part_load_equivalence)
            * full_weight
        )
        if not self.injected:
            # Jets meter by volume, so the mixture richens as the air thins.
            ratio = ratio * np.sqrt(
                system.jetting_air_density_kg_m3 / np.asarray(density)
            )
        return ratio

    def _fuel_rate(
        self,
        charge: Numeric,
        rpm: Numeric,
        density: Numeric,
        closed: Numeric,
        imep: Numeric,
    ) -> Numeric:
        indicated_w = (
            charge * imep * self.engine.displacement_cc * 1e-6 * np.asarray(rpm) / 120
        )
        return indicated_w / self.energy * self._equivalence(charge, closed, density)

    def idle_fuel(self, density: Numeric) -> Numeric:
        """Fuel flow at governed idle with the clutch disengaged."""
        charge = self._idle_charge(density)
        imep = self.idle_imep * np.asarray(density) / AIR_REFERENCE
        return self._fuel_rate(charge, self.engine.idle_rpm, density, charge, imep)

    def limits(self, rpm: Numeric, density: Numeric) -> tuple[Numeric, Numeric]:
        """Lowest fired and full-load brake torque at a coupled engine speed."""
        friction = self.fmep(rpm)
        imep = self._full_imep(rpm, density, friction)
        closed = self._closed_charge(rpm, density, imep)
        return self._shaft(closed, imep, friction), self._shaft(1.0, imep, friction)

    def operate(
        self, rpm: Numeric, torque: Numeric, density: Numeric, *, shaft_only=False
    ) -> Any:
        """Meet a brake-torque demand, returning shaft torque, load and fuel.

        Demand below the lowest available torque returns that torque; the
        caller supplies the difference with the brakes. ``load`` is the share
        of the range between the closed and full-load torque.
        """
        rpm, torque = np.broadcast_arrays(np.asarray(rpm, float), torque)
        friction = self.fmep(rpm)
        imep = self._full_imep(rpm, density, friction)
        closed = self._closed_charge(rpm, density, imep)
        charge = np.clip(
            (torque / self.mep_to_torque + friction + self.pumping)
            / (imep + self.pumping),
            closed,
            1,
        )
        shaft = self._shaft(charge, imep, friction)
        cutoff, cut = self.fuel_cut_rpm, False
        if cutoff is not None:
            # With fuel cut, the closed throttle pumps air without combustion.
            motoring = -(friction + self.pumping * (1 - closed)) * self.mep_to_torque
            cut = (torque <= motoring) & (rpm >= cutoff)
            shaft = np.where(cut, motoring, shaft)
        if shaft_only:
            return shaft
        fuel = self._fuel_rate(charge, rpm, density, closed, imep)
        load = np.divide(
            charge - closed,
            1 - closed,
            out=np.zeros_like(charge),
            where=closed < 1,
        )
        return shaft, np.where(cut, 0.0, load), np.where(cut, 0.0, fuel)


def overall_ratios(vehicle: Vehicle) -> tuple[float, ...]:
    drive = vehicle.drivetrain
    return tuple(drive.primary_ratio * gear * drive.final_ratio for gear in drive.gears)


def rpm_per_mps(vehicle: Vehicle) -> tuple[float, ...]:
    return tuple(
        ratio / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S)
        for ratio in overall_ratios(vehicle)
    )
