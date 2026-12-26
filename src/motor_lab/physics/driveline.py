"""Gear ratios and gearbox losses."""

from ..units import RPM_TO_RAD_S, Numeric
from ..vehicles import Vehicle
from ..vehicles.gearbox import Gearing


def gearbox_drag(drivetrain: Gearing, rpm: Numeric) -> Numeric:
    """Torque lost at the gearbox input whatever the load, in newton metres."""
    return drivetrain.drag_nm + drivetrain.drag_nm_per_krpm * rpm / 1000


def overall_ratios(vehicle: Vehicle) -> tuple[float, ...]:
    drive = vehicle.drivetrain
    return tuple(drive.primary_ratio * gear * drive.final_ratio for gear in drive.gears)


def rpm_per_mps(vehicle: Vehicle) -> tuple[float, ...]:
    return tuple(
        ratio / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S)
        for ratio in overall_ratios(vehicle)
    )
