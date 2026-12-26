"""Fuel, torque and losses of an engine at any speed and load."""

from math import inf, pi, sqrt
from typing import NamedTuple

import numpy as np

from ..compiled import compiled, flat, formula
from ..units import RPM_TO_RAD_S, Numeric
from ..vehicles import Fuel
from ..vehicles.engine import ColdStart, Engine, FuelInjection
from .torque_curve import TorqueCurve, clamp, full_load_torque

AIR_REFERENCE = 101325 / (287.05 * 288.15)


def indicated_efficiency(engine: Engine) -> float:
    """Share of the fuel's energy that reaches the pistons, before friction.

    The first factor is the ideal fuel-air cycle at this compression. The
    second is the heat lost to the walls, which weighs more in a small cylinder
    because it has more wall for its volume.
    """
    if engine.indicated_efficiency is not None:
        return engine.indicated_efficiency
    litres = engine.displacement_cc / engine.cylinders / 1000
    walls = engine.wall_heat_share * (0.5 / litres) ** (1 / 3)
    return (1 - engine.compression_ratio**-0.27) * (1 - walls)


def cold_engine_excess(
    cold: ColdStart, distance_m: float, temperature_k: float
) -> float:
    """Extra share of fuel burned at a distance from a cold start.

    The extra shrinks in a straight line to nothing at ``warm_after_km``. The air
    counts from -10 to 30 °C, the range the source covers.
    """
    celsius = clamp(temperature_k - 273.15, -10, 30)
    left = max(0.0, 1 - distance_m / 1000 / cold.warm_after_km)
    return cold.extra_fuel_at_0c * (1 - celsius / cold.no_extra_at_c) ** 2 * left


class EngineFigures(NamedTuple):
    """What the formulas below know of an engine. Pressures are in pascals."""

    curve_rpm: np.ndarray
    curve_torque: np.ndarray
    max_torque: float
    max_power: float
    idle_rpm: float
    displacement_m3: float
    mep_to_torque: float
    friction: tuple[float, float, float]  # for each power of 1000 rpm
    accessory_w: float
    pumping: float
    energy: float  # joules at the pistons per kilogram of fuel
    idle_losses: float
    idle_imep: float
    # Fuel system. Injection cuts the fuel on a closed throttle above ``cut_rpm``.
    injected: bool
    cut_rpm: float
    idle_blend_air: float
    enrich_above_air: float
    idle_equivalence: float
    part_load_equivalence: float
    full_load_equivalence: float
    jetting_density: float


@formula
def fmep(engine: EngineFigures, rpm: float) -> float:
    """Mechanical friction plus the accessory drive, as a mean effective pressure."""
    constant, linear, square = engine.friction
    krpm = rpm / 1000
    accessory = engine.accessory_w / (
        max(rpm, 1.0) * RPM_TO_RAD_S * engine.mep_to_torque
    )
    return accessory + 1e5 * (constant + linear * krpm + square * krpm**2)


@formula
def full_imep(
    engine: EngineFigures, rpm: float, density: float, friction: float
) -> float:
    """Gross indicated MEP with a full air charge at this density."""
    torque = full_load_torque(
        engine.curve_rpm, engine.curve_torque, engine.max_torque, engine.max_power, rpm
    )
    return (torque / engine.mep_to_torque + friction) * density / AIR_REFERENCE


@formula
def full_torque(engine: EngineFigures, rpm: float, density: float) -> float:
    """Brake torque at full load."""
    friction = fmep(engine, rpm)
    return (full_imep(engine, rpm, density, friction) - friction) * engine.mep_to_torque


@formula
def idle_charge(engine: EngineFigures, density: float) -> float:
    """Air charge that holds idle speed with no brake load."""
    imep = engine.idle_imep * density / AIR_REFERENCE
    return engine.idle_losses / (imep + engine.pumping)


@formula
def closed_charge(
    engine: EngineFigures, rpm: float, density: float, imep: float
) -> float:
    """Choked flow past a closed throttle keeps the idle air mass rate."""
    charge = idle_charge(engine, density)
    if rpm <= engine.idle_rpm:
        return charge
    idle_air = charge * engine.idle_imep * density / AIR_REFERENCE * engine.idle_rpm
    return idle_air / (imep * rpm)


@formula
def shaft_torque(
    engine: EngineFigures, charge: float, imep: float, friction: float
) -> float:
    bmep = charge * imep - friction - engine.pumping * (1 - charge)
    return bmep * engine.mep_to_torque


@formula
def fuel_rate(
    engine: EngineFigures,
    charge: float,
    rpm: float,
    density: float,
    closed: float,
    imep: float,
) -> float:
    idle_weight = min(max(1 - (charge - closed) / engine.idle_blend_air, 0.0), 1.0)
    rich = engine.enrich_above_air
    full_weight = min(max((charge - rich) / (1 - rich), 0.0), 1.0) ** 2
    part = engine.part_load_equivalence
    equivalence = (
        part
        + (engine.idle_equivalence - part) * idle_weight
        + (engine.full_load_equivalence - part) * full_weight
    )
    if not engine.injected:
        # Jets meter by volume, so the mixture richens as the air thins.
        equivalence *= sqrt(engine.jetting_density / density)
    indicated_w = charge * imep * engine.displacement_m3 * rpm / 120
    return indicated_w / engine.energy * equivalence


@formula
def operate(
    engine: EngineFigures, rpm: float, torque: float, density: float
) -> tuple[float, float, float]:
    """Meet a brake-torque demand, giving shaft torque, load and fuel per second.

    Demand below the lowest available torque returns that torque; the caller
    supplies the difference with the brakes. The load is the share of the range
    between the closed and full-load torque.
    """
    friction = fmep(engine, rpm)
    imep = full_imep(engine, rpm, density, friction)
    closed = closed_charge(engine, rpm, density, imep)
    if rpm >= engine.cut_rpm:
        # With fuel cut, the closed throttle pumps air without combustion.
        motoring = -(friction + engine.pumping * (1 - closed)) * engine.mep_to_torque
        if torque <= motoring:
            return motoring, 0.0, 0.0
    charge = (torque / engine.mep_to_torque + friction + engine.pumping) / (
        imep + engine.pumping
    )
    charge = min(max(charge, closed), 1.0)
    return (
        shaft_torque(engine, charge, imep, friction),
        (charge - closed) / (1 - closed) if closed < 1 else 0.0,
        fuel_rate(engine, charge, rpm, density, closed, imep),
    )


@compiled
def _operate_all(
    engine: EngineFigures, rpm: np.ndarray, torque: np.ndarray, density: np.ndarray
) -> np.ndarray:
    result = np.empty((3, len(rpm)))
    for i in range(len(rpm)):
        result[:, i] = operate(engine, rpm[i], torque[i], density[i])
    return result


@compiled
def _full_torque_all(
    engine: EngineFigures, rpm: np.ndarray, density: np.ndarray
) -> np.ndarray:
    result = np.empty(len(rpm))
    for i in range(len(rpm)):
        result[i] = full_torque(engine, rpm[i], density[i])
    return result


@compiled
def _idle_fuel_all(engine: EngineFigures, density: np.ndarray) -> np.ndarray:
    result = np.empty(len(density))
    for i in range(len(density)):
        charge = idle_charge(engine, density[i])
        imep = engine.idle_imep * density[i] / AIR_REFERENCE
        result[i] = fuel_rate(engine, charge, engine.idle_rpm, density[i], charge, imep)
    return result


class EngineModel:
    """Warm four-stroke engine shared by every fuel system.

    Brake mean effective pressure follows a Willans-type balance with the
    trapped air charge ``x`` (1 at full load):

        bmep = x · imep_full(rpm, air) − fmep(rpm) − pmep_closed · (1 − x)

    Fuel burns at a constant gross indicated efficiency, multiplied by the
    fuel system's equivalence ratio. A closed throttle passes the idle air
    charge; a carburetor keeps burning it, while fuel injection can cut fuel.
    The methods take arrays, which broadcast. ``figures`` feeds the formulas.
    """

    def __init__(self, engine: Engine, curve: TorqueCurve, fuel: Fuel):
        system, friction = engine.fuel_system, engine.friction
        injected = isinstance(system, FuelInjection)
        cut_rpm = system.fuel_cut_rpm if injected else None
        figures = EngineFigures(
            curve_rpm=np.array([point.rpm for point in curve.points]),
            curve_torque=np.array([point.torque_nm for point in curve.points]),
            max_torque=curve.max_torque_nm,
            max_power=curve.max_power_w,
            idle_rpm=engine.idle_rpm,
            displacement_m3=engine.displacement_cc * 1e-6,
            mep_to_torque=engine.displacement_cc * 1e-6 / (4 * pi),
            friction=(
                friction.constant_bar,
                friction.per_krpm_bar,
                friction.per_krpm2_bar,
            ),
            accessory_w=engine.accessory_power_w,
            pumping=engine.closed_pumping_mep_bar * 1e5,
            energy=indicated_efficiency(engine) * fuel.lower_heating_value_mj_kg * 1e6,
            idle_losses=0.0,
            idle_imep=0.0,
            injected=injected,
            cut_rpm=inf if cut_rpm is None else float(cut_rpm),
            idle_blend_air=system.idle_blend_air,
            enrich_above_air=system.enrich_above_air,
            idle_equivalence=system.idle_equivalence,
            part_load_equivalence=system.part_load_equivalence,
            full_load_equivalence=system.full_load_equivalence,
            jetting_density=0.0 if injected else system.jetting_air_density_kg_m3,
        )
        losses = fmep(figures, figures.idle_rpm)
        self.figures = figures._replace(
            idle_losses=losses + figures.pumping,
            idle_imep=full_imep(figures, figures.idle_rpm, AIR_REFERENCE, losses),
        )
        if not 0 < idle_charge(self.figures, AIR_REFERENCE) < 1:
            raise ValueError(
                "Engine friction and pumping exceed the full-load torque at idle"
            )

    def torque(self, rpm: Numeric, density: Numeric) -> np.ndarray:
        """Brake torque at full load."""
        shape, values = flat(rpm, density)
        return _full_torque_all(self.figures, *values).reshape(shape)

    def operate(self, rpm: Numeric, torque: Numeric, density: Numeric) -> np.ndarray:
        """Shaft torque, load and fuel per second at each demand. See ``operate``."""
        shape, values = flat(rpm, torque, density)
        return _operate_all(self.figures, *values).reshape(3, *shape)

    def limits(self, rpm: Numeric, density: Numeric) -> tuple[Numeric, Numeric]:
        """Lowest fired and full-load brake torque at a coupled engine speed."""
        fired = self.figures._replace(cut_rpm=inf)
        shape, values = flat(rpm, -inf, density)
        return _operate_all(fired, *values)[0].reshape(shape), self.torque(rpm, density)

    def idle_fuel(self, density: Numeric) -> np.ndarray:
        """Fuel flow at governed idle with the clutch disengaged."""
        shape, values = flat(density)
        return _idle_fuel_all(self.figures, *values).reshape(shape)
