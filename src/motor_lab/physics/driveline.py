"""Gear ratios and gearbox losses."""

from ..compiled import formula
from ..units import RPM_TO_RAD_S
from ..vehicles import Vehicle


@formula
def gearbox_drag(drag_nm: float, drag_nm_per_krpm: float, rpm: float) -> float:
    """Torque lost at the gearbox input whatever the load, in newton metres."""
    return drag_nm + drag_nm_per_krpm * rpm / 1000


def overall_ratios(vehicle: Vehicle) -> tuple[float, ...]:
    drive = vehicle.drivetrain
    return tuple(drive.primary_ratio * gear * drive.final_ratio for gear in drive.gears)


def rpm_per_mps(vehicle: Vehicle) -> tuple[float, ...]:
    return tuple(
        ratio / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S)
        for ratio in overall_ratios(vehicle)
    )
