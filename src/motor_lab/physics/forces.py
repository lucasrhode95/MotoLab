"""Forces of the road and the air, and what the tyres can hold."""

from dataclasses import dataclass
from math import sqrt
from typing import NamedTuple

from ..compiled import formula
from ..road import LocalRoad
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


class Axles(NamedTuple):
    """How the weight sits on the wheels, and how much they hold."""

    grip_coefficient: float
    lift: float  # height of the centre of gravity over the wheelbase
    front_share: float
    # Share of the weight on the driven wheels, and of the load moved rearward.
    driven_share: float
    driven_transfer: float


def axles_of(chassis: MotorcycleChassis | CarChassis) -> Axles:
    return Axles(
        chassis.grip_coefficient,
        chassis.cg_height_m / chassis.wheelbase_m,
        1 - chassis.rear_share,
        *chassis.driven_load,
    )


@formula
def drive_limits(
    axles: Axles, normal_n: float, grade_n: float, mass: float, acceleration: float
) -> tuple[float, float]:
    """Traction of the driven wheels and the remaining front normal force, in newtons."""
    transfer = (mass * acceleration + grade_n) * axles.lift
    driven = normal_n * axles.driven_share + transfer * axles.driven_transfer
    driven = min(max(driven, 0.0), normal_n)
    front = normal_n * axles.front_share - transfer
    return axles.grip_coefficient * driven, front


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
