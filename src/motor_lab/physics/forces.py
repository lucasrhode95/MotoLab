"""Forces of the road and the air, and what the tyres can hold."""

from dataclasses import dataclass
from math import sqrt

import numpy as np

from ..road import LocalRoad
from ..units import Numeric
from ..vehicles import Vehicle
from ..vehicles.chassis import CarChassis, MotorcycleChassis

G = 9.80665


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
