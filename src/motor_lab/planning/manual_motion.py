"""How a vehicle with a clutch moves over one interval."""

from math import isfinite, isnan, nan, sqrt
from typing import NamedTuple

from ..compiled import formula
from ..physics.driveline import gearbox_drag
from ..physics.engine import fmep, full_torque, operate
from ..physics.forces import G
from ..units import RPM_TO_RAD_S
from .motion import Machine, Road, band_cost, corner_load, governor, road_force
from .score import (
    brake_cost,
    corner_cost,
    fuel_cost,
    lug_cost,
    rev_cost,
    time_cost,
    tip_in,
)


class Clutch(NamedTuple):
    """How fast the driver shifts and the clutch closes."""

    shift_time_s: float
    click_time_s: float
    engage_s: float
    sync_max_s: float


class Stroke(NamedTuple):
    """What happens over an interval ridden declutched or in one gear."""

    duration: float
    fuel: float
    load: float
    brake: float  # negative marks an impossible ride
    drive: float
    cost: float


@formula
def engagement(
    car: Machine, clutch: Clutch, gear: int, v0: float, prior: int
) -> tuple[float, float, float, float]:
    """Clutch delay, work drawn from the wheels, slip heat and time to match speeds.

    ``prior`` is the gear before a shift, or 0 from the declutched state. The
    clutch brings the crank from its free speed to the gearbox speed: the wheels
    supply J·ω·(ω − ω₀), of which ½J·(ω − ω₀)² is slip heat and the remainder the
    crank's kinetic energy.
    """
    engine, inertia = car.engine, car.crank_inertia
    idle = engine.idle_rpm * RPM_TO_RAD_S
    target = v0 * car.rpm_factors[gear] * RPM_TO_RAD_S
    start = idle
    if prior:
        rpm = max(v0 * car.rpm_factors[prior], engine.idle_rpm)
        losses = (fmep(engine, rpm) + engine.pumping) * engine.mep_to_torque
        slowed = losses * clutch.shift_time_s / inertia
        start = max(idle, rpm * RPM_TO_RAD_S - slowed)
    if target <= idle:
        # Below idle, the first-gear launch slips at launch RPM instead.
        start = target
    difference = target - start
    sync_time = clutch.engage_s + min(
        clutch.sync_max_s, inertia * abs(difference) / car.clutch_limit
    )
    delay = sync_time + (clutch.shift_time_s if prior else 0.0)
    return (
        delay,
        inertia * target * difference,
        0.5 * inertia * difference**2,
        sync_time,
    )


@formula
def spin_up(car: Machine, rpm: float, density: float) -> tuple[float, float]:
    """Seconds and fuel to bring the engine from idle to a launch speed."""
    idle = car.engine.idle_rpm
    middle = (idle + rpm) / 2
    torque = full_torque(car.engine, middle, density)
    time = car.crank_inertia * (rpm - idle) * RPM_TO_RAD_S / max(torque, 1e-9)
    return time, time * operate(car.engine, middle, torque, density)[2]


@formula
def stroke(
    car: Machine,
    road: Road,
    i: int,
    v0: float,
    v1: float,
    mode: int,
    closed: bool,
    gap: float,
    work: float,
) -> Stroke:
    """Ride an interval declutched (mode 0) or in gear ``mode``.

    In gear, ``closed`` holds the throttle closed; otherwise the engine supplies
    the demand. Brakes cover the remaining force, so a negative brake marks an
    impossible pair. A shift keeps the clutch open for the first ``gap`` seconds
    and takes ``work`` from the wheels as it closes; an upshift gives work back.
    """
    score = car.score
    _, duration, _, force = road_force(car, road, i, v0, v1)
    drive = load = flow = coupled = tip_cost = lugging = 0.0
    if mode:
        share = max(1 - gap / duration, 1e-9)
        coupled = share * duration
        drive, load, flow, rpm = _through_gear(
            car, road, i, v0, v1, mode, closed, share, work
        )
        flow *= road.burn[i]
        lugging = lug_cost(score, rpm, load, coupled)
    fuel = flow * coupled + road.idle_flow[i] * (duration - coupled)
    factor = car.rpm_factors[mode]
    if gap > 0:
        # The throttle was closed for the shift.
        rpm = max(v0 * factor, car.engine.idle_rpm)
        tip_cost, extra = tip_in(score, rpm, load, flow, coupled)
        fuel += extra
    brake = drive - force
    cost = (
        time_cost(score, duration, band_cost(car, road, i, v0, v1, duration))
        + fuel_cost(score, fuel)
        + brake_cost(score, brake, road.brake_capacity[i], duration)
        + rev_cost(score, v0 * factor, v1 * factor, duration)
        + tip_cost
        + lugging
    )
    if road.curvature[i]:
        _, share = corner_load(car.mass, v0, v1, road.curvature[i], road.grip[i])
        cost += corner_cost(score, share, duration)
    return Stroke(duration, fuel, load, brake, drive, cost)


@formula
def _through_gear(
    car: Machine,
    road: Road,
    i: int,
    v0: float,
    v1: float,
    gear: int,
    closed: bool,
    share: float,
    work: float,
) -> tuple[float, float, float, float]:
    """Push on the road, load, fuel per second and engine speed in gear.

    ``share`` is the part of the time that the clutch is closed.
    """
    mean, _, acceleration, force = road_force(car, road, i, v0, v1)
    ratio, efficiency = car.ratios[gear], car.efficiency
    rpm = mean * car.rpm_factors[gear]
    crank = car.crank_inertia * ratio * acceleration + gearbox_drag(
        car.drag_nm, car.drag_nm_per_krpm, rpm
    )
    sync_force = work / road.length[i]
    demand = -1e9
    if not closed:
        needed = (force + sync_force) / share
        demand = needed / ratio * (1 / efficiency if needed >= 0 else efficiency)
        demand += crank
    shaft, load, flow = operate(car.engine, max(rpm, 1.0), demand, road.density[i])
    wheel = shaft - crank
    drive = wheel * ratio * (efficiency if wheel >= 0 else 1 / efficiency)
    return drive * share - sync_force, load, flow, rpm


@formula
def _closed_surplus(
    car: Machine, road: Road, i: int, v0: float, v1: float, gear: int
) -> float:
    """Brake force left over with the throttle closed in gear."""
    _, _, _, force = road_force(car, road, i, v0, v1)
    return _through_gear(car, road, i, v0, v1, gear, True, 1.0, 0.0)[0] - force


@formula
def natural_end(car: Machine, road: Road, i: int, v0: float, mode: int) -> float:
    """End speed of an unbraked interval, declutched or on a closed throttle.

    Declutched, the force balance at the mean speed is a quadratic in the end
    speed. In gear, Newton steps start from that solution. The result is nudged
    down so any residual becomes a small brake force, keeping the interval
    physically valid and its energy balance exact. NaN if there is none.
    """
    inertia, drag = car.inertial_mass / (2 * road.length[i]), road.drag[i]
    offset = v0 / 2 + road.headwind[i]
    speed = nan
    for sign in (1, -1):
        a = inertia + sign * drag / 4
        b = sign * drag * offset
        c = sign * drag * offset**2 + road.resist[i] - inertia * v0**2
        disc = b**2 - 4 * a * c
        if disc < 0:
            continue
        root = (-b + sqrt(disc)) / (2 * a)
        if root >= 0 and sign * (root / 2 + offset) >= 0:
            speed = root
            break
    if mode:
        if isnan(speed):
            speed = 0.0
        step = 1e-4
        for _ in range(4):
            brake = _closed_surplus(car, road, i, v0, speed, mode)
            ahead = _closed_surplus(car, road, i, v0, speed + step, mode)
            slope = (ahead - brake) / step
            if slope < 0:
                speed = max(0.0, speed - brake / slope)
        brake = _closed_surplus(car, road, i, v0, speed, mode)
        if abs(brake) > 1e-6 * car.inertial_mass * G:
            return nan
    return speed - 1e-7 if speed > 1e-6 else nan


@formula
def _open_surplus(
    car: Machine,
    road: Road,
    i: int,
    v0: float,
    v1: float,
    gear: int,
    gap: float,
    work: float,
) -> float:
    """Push left over at full throttle in gear."""
    mean, _, acceleration, force = road_force(car, road, i, v0, v1)
    ratio, length = car.ratios[gear], road.length[i]
    rpm = mean * car.rpm_factors[gear]
    torque = full_torque(car.engine, rpm, road.density[i]) * governor(car, rpm)
    torque -= (
        gearbox_drag(car.drag_nm, car.drag_nm_per_krpm, rpm)
        + car.crank_inertia * ratio * acceleration
    )
    share = max(0.0, 1 - gap * mean / length)
    return torque * ratio * car.efficiency * share - work / length - force


@formula
def pulled_end(
    car: Machine, road: Road, i: int, v0: float, gear: int, gap: float, work: float
) -> float:
    """End speed of an interval ridden at full throttle in one gear.

    Newton steps on the force balance at the mean speed. As in
    ``natural_end``, the result is nudged down to keep the interval valid.
    ``gap`` and ``work`` are those of ``stroke``.
    """
    lever = car.ratios[gear] * car.efficiency
    inertia = car.inertial_mass + car.crank_inertia * car.ratios[gear] * lever
    inertia /= 2 * road.length[i]
    # Only an open clutch lets the vehicle slow down here.
    slowest = v0 / 2 if gap > 0 else v0
    push = max(0.0, _open_surplus(car, road, i, v0, v0, gear, gap, work))
    speed, step = sqrt(v0**2 + push / inertia), 1e-4
    for _ in range(4):
        force = _open_surplus(car, road, i, v0, speed, gear, gap, work)
        ahead = _open_surplus(car, road, i, v0, speed + step, gear, gap, work)
        slope = (ahead - force) / step
        if slope < 0:
            speed = max(slowest, speed - force / slope)
    left = _open_surplus(car, road, i, v0, speed, gear, gap, work)
    return speed - 1e-7 if abs(left) <= 1e-6 * car.inertial_mass * G else nan


@formula
def through_shift(
    car: Machine, road: Road, i: int, speed: float, gear: int, gap: float, work: float
) -> tuple[bool, float, float]:
    """Carry a gear shift with ``gap`` seconds left through one interval.

    Returns whether the clutch closes in it, the end speed with full throttle
    from then on, and the end speed without closing the clutch.
    """
    coasted = natural_end(car, road, i, speed, 0)
    if isfinite(coasted) and gap * (speed + coasted) < 2 * road.length[i]:
        return True, pulled_end(car, road, i, speed, gear, gap, work), coasted
    return False, coasted, coasted
