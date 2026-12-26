"""How a car with a torque converter and a shift map moves over an interval."""

from math import isfinite, nan, sqrt
from typing import NamedTuple

import numpy as np

from ..compiled import compiled, formula, interpolate
from ..physics.driveline import gearbox_drag
from ..physics.engine import full_torque, operate
from ..physics.forces import G
from ..units import RPM_TO_RAD_S
from .edges import Edges, edge_room, first_edges, put
from .motion import (
    GLIDE_SEGMENTS,
    STOP_SPEED,
    Grid,
    Machine,
    Road,
    band_cost,
    corner_load,
    governor,
    may_arrive,
    move_between,
    road_force,
    tyres_hold,
)
from .score import brake_cost, corner_cost, fuel_cost, rev_cost, time_cost


class Gearbox(NamedTuple):
    """The torque converter and the shift map."""

    # The converter by its speed ratio, gearbox over engine.
    speed_ratio: np.ndarray
    multiplication: np.ndarray
    # Engine torque over its speed squared. It fades to zero at ratio 1.
    capacity_ratio: np.ndarray
    capacity: np.ndarray
    # Gearbox and engine speed for one unit of gearbox torque.
    gearbox_speed: np.ndarray
    engine_speed: np.ndarray
    lockup_rpm: float
    lockup_from_gear: int
    # Gearbox speeds that shift up and down, by accelerator position.
    pedals: np.ndarray
    shift_up: np.ndarray
    shift_down: np.ndarray
    upshift_limit: float
    pedal_at_no_load: float


class Ride(NamedTuple):
    """What the engine and brakes do over an interval."""

    duration: float
    fuel: float
    load: float
    brake: float  # negative marks an impossible ride
    drive: float
    spare: float  # engine torque left; negative asks for too much
    first_rpm: float
    last_rpm: float
    slip_j: float  # heat in the converter
    locked: bool


@formula
def through_converter(box: Gearbox, speed: float, torque: float) -> tuple[float, float]:
    """Engine speed and torque that give this gearbox speed and torque.

    Speeds are in rad/s. The torque must not be negative.
    """
    root = sqrt(max(torque, 1e-9))
    engine = max(
        root * interpolate(speed / root, box.gearbox_speed, box.engine_speed),
        speed / box.speed_ratio[-1],
    )
    return engine, torque / interpolate(
        speed / engine, box.speed_ratio, box.multiplication
    )


@formula
def creep(box: Gearbox, speed: float, engine: float) -> tuple[float, float]:
    """Gearbox and engine torque while the engine holds its idle speed."""
    ratio = min(max(speed / engine, 0.0), 1.0)
    load = interpolate(ratio, box.capacity_ratio, box.capacity) * engine**2
    return load * interpolate(ratio, box.speed_ratio, box.multiplication), load


@formula
def settle(
    car: Machine, box: Gearbox, gear: int, speed: float, pedal: float, able: np.ndarray
) -> int:
    """The gear the shift map picks, coming from ``gear``.

    ``able`` tells by gear which ones can deliver the force. The gearbox drops
    from one that cannot, as in a kickdown.
    """
    factors, top = car.rpm_factors, len(car.rpm_factors) - 1
    up = min(interpolate(pedal, box.pedals, box.shift_up), box.upshift_limit)
    chosen = gear
    while chosen < top and speed * factors[chosen] >= up:
        chosen += 1
    if chosen == gear:
        down = interpolate(pedal, box.pedals, box.shift_down)
        # A lower gear must not call for the next shift up at once.
        while (
            chosen > 1
            and speed * factors[chosen] < down
            and speed * factors[chosen - 1] < up
        ):
            chosen -= 1
    while (
        chosen > 1 and not able[chosen] and speed * factors[chosen - 1] <= car.redline
    ):
        chosen -= 1
    return chosen


@formula
def pedal_for(car: Machine, box: Gearbox, force: float, speed: float) -> float:
    """Accelerator position, which follows the power asked for."""
    if force <= 0:
        return 0.0
    share = min(force * speed / (car.engine.max_power * car.efficiency), 1.0)
    return box.pedal_at_no_load + (1 - box.pedal_at_no_load) * share


@formula
def ride(
    car: Machine,
    box: Gearbox,
    road: Road,
    i: int,
    v0: float,
    v1: float,
    gear: int,
    closed: bool,
) -> Ride:
    """Ride an interval in a gear, meeting the road's demand.

    ``closed`` keeps the throttle closed instead, whatever the demand. The
    brakes cover the remainder, so a negative brake marks an impossible pair.
    """
    mean, duration, acceleration, force = road_force(car, road, i, v0, v1)
    efficiency, inertia = car.efficiency, car.crank_inertia
    ratio, factor = car.ratios[gear], car.rpm_factors[gear]
    drag = gearbox_drag(car.drag_nm, car.drag_nm_per_krpm, mean * factor)
    demand = -1e9
    if not closed:
        demand = force / ratio * (1 / efficiency if force >= 0 else efficiency) + drag
    idle_rpm = car.engine.idle_rpm
    locked = gear >= box.lockup_from_gear and v0 * factor >= box.lockup_rpm
    slip = 0.0
    if locked:
        # Engine and gearbox turn together.
        rpm, first, last = (
            max(mean * factor, idle_rpm),
            max(v0 * factor, idle_rpm),
            max(v1 * factor, idle_rpm),
        )
        spin_up = inertia * ratio * acceleration
        asked = demand + spin_up
    else:
        # Through the fluid, the engine turns faster than the gearbox.
        idle, to_input = idle_rpm * RPM_TO_RAD_S, factor * RPM_TO_RAD_S
        torque, asked = creep(box, mean * to_input, idle)
        middle = start = end = idle
        if demand > torque:
            torque = demand
            middle, asked = through_converter(box, mean * to_input, torque)
            middle = max(middle, idle)
            if v0 > STOP_SPEED:
                start = max(through_converter(box, v0 * to_input, torque)[0], idle)
            end = max(through_converter(box, v1 * to_input, torque)[0], idle)
        asked += inertia * (end - start) / duration
        slip = max(asked * middle - torque * mean * to_input, 0.0) * duration
        rpm, first, last = (
            middle / RPM_TO_RAD_S,
            start / RPM_TO_RAD_S,
            end / RPM_TO_RAD_S,
        )
    density = road.density[i]
    shaft, load, flow = operate(car.engine, rpm, asked, density)
    full = full_torque(car.engine, rpm, density) * governor(car, rpm)
    delivered = (shaft - spin_up if locked else torque) - drag
    drive = delivered * ratio * (efficiency if delivered >= 0 else 1 / efficiency)
    return Ride(
        duration,
        flow * road.burn[i] * duration,
        load,
        drive - force,
        drive,
        full - asked,
        first,
        last,
        slip,
        locked,
    )


@formula
def _engine_cost(car: Machine, road: Road, i: int, done: Ride) -> float:
    """Fuel, hard braking and high engine speed, in score units."""
    score, brake = car.score, max(0.0, done.brake)
    return (
        fuel_cost(score, done.fuel)
        + brake_cost(score, brake, road.brake_capacity[i], done.duration)
        + rev_cost(score, done.first_rpm, done.last_rpm, done.duration)
    )


@formula
def _ride_cost(
    car: Machine, road: Road, i: int, v0: float, v1: float, done: Ride
) -> float:
    duration = done.duration
    tracking = band_cost(car, road, i, v0, v1, duration)
    cost = time_cost(car.score, duration, tracking) + _engine_cost(car, road, i, done)
    if road.curvature[i]:
        _, share = corner_load(car.mass, v0, v1, road.curvature[i], road.grip[i])
        cost += corner_cost(car.score, share, duration)
    return cost


@formula
def highest_rpm(car: Machine) -> float:
    # A shift lands at the end of its interval, so allow a small overshoot.
    return 1.02 * car.redline


@compiled
def segment(
    car: Machine,
    box: Gearbox,
    road: Road,
    grid: Grid,
    i: int,
    rows: np.ndarray,
    columns: np.ndarray,
) -> Edges:
    """Edges of one interval between some positions on the speed grid."""
    speeds, gears = grid.speeds, grid.gear_count
    count, n = len(speeds), 0
    edges = edge_room(1024)
    able, possible = np.empty((2, gears + 1), np.bool_)
    prices = np.empty(gears + 1)
    rides = [Ride(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False)] * (gears + 1)
    wait_cost = time_cost(car.score, road.wait_s[i], 0.0) + fuel_cost(
        car.score, road.wait_kg[i]
    )
    for row in rows:
        v0 = speeds[row]
        for column in columns:
            v1 = speeds[column]
            move = move_between(car, road, i, v0, v1)
            if not move.allowed or (move.force > 0 and move.front < 0):
                continue
            launching = v0 * car.rpm_factors[1] < car.engine.idle_rpm
            if launching and move.acceleration > car.launch_max_accel:
                continue
            hold = min(move.traction, move.capacity) + 1e-6
            for gear in range(1, gears + 1):
                done = ride(car, box, road, i, v0, v1, gear, False)
                able[gear] = (
                    done.spare >= -1e-6
                    and done.drive <= hold
                    and v1 * car.rpm_factors[gear] <= highest_rpm(car)
                )
                possible[gear] = (
                    able[gear]
                    and done.brake >= -1e-6 * car.inertial_mass
                    and done.brake <= road.brake_capacity[i] + 1e-9
                )
                prices[gear] = _engine_cost(car, road, i, done)
                rides[gear] = done
            pedal = pedal_for(car, box, move.force, (v0 + v1) / 2)
            if n + gears > len(edges.tails):
                edges = first_edges(edges, n, 2 * len(edges.tails))
            for prior in range(1, gears + 1):
                gear = settle(car, box, prior, v0, pedal, able)
                if not possible[gear]:
                    continue
                done = rides[gear]
                n = put(
                    edges,
                    n,
                    (prior - 1) * count + row,
                    (gear - 1) * count + column,
                    move.base_cost + prices[gear] + wait_cost,
                    done.duration + road.wait_s[i],
                    done.fuel + road.wait_kg[i],
                    done.load,
                    max(0.0, done.brake),
                    done.drive,
                    1,
                )
    return first_edges(edges, n, n)


@formula
def free_end(
    car: Machine, box: Gearbox, road: Road, i: int, v0: float, gear: int, pull: bool
) -> float:
    """End speed at full throttle or, without ``pull``, with it closed.

    Secant steps on the acceleration, which the balance is almost linear in.
    The result is nudged down so the brakes or a little less throttle take up
    the residual. NaN if there is none.
    """
    double = 2 * road.length[i]
    limit = 1e-5 if pull else 1e-6 * car.inertial_mass * G
    acceleration = here = 0.0
    trial, converged = 0.0, False
    for step in range(10):
        before, last, acceleration = here, acceleration, trial
        end = sqrt(max(v0**2 + double * acceleration, 0.0))
        done = ride(car, box, road, i, v0, end, gear, not pull)
        here = done.spare if pull else done.brake
        converged = abs(here) <= limit
        if step == 0:
            trial = 1e-5
            continue
        if abs(here) <= 1e-4 * limit:
            break
        moved = acceleration - last
        slope = (here - before) / moved if moved else 0.0
        if slope >= 0:
            break
        trial = min(max(acceleration - here / slope, -10.0), 10.0)
    speed = sqrt(max(v0**2 + double * acceleration, 0.0))
    return speed - 1e-7 if converged and speed > 1e-6 else nan


@compiled
def held_edges(
    car: Machine,
    box: Gearbox,
    road: Road,
    grid: Grid,
    first: int,
    last: int,
    pull: bool,
) -> Edges:
    """Closed or full throttle over several intervals, through the gears."""
    speeds, size = grid.speeds, grid.layer_size
    count, intervals = len(speeds), len(road.length)
    factors, pedal = car.rpm_factors, 1.0 if pull else 0.0
    able = np.ones(grid.gear_count + 1, np.bool_)
    edges, n = edge_room(1024), 0
    for start in range(first, last):
        for prior in range(1, grid.gear_count + 1):
            for column in range(count):
                speed = speeds[column]
                rpm = speed * factors[prior]
                # Skip the gears that would shift at once: the next interval
                # starts from the one they lead to.
                if (
                    not grid.allowed[start, column]
                    or speed < 1
                    or rpm > highest_rpm(car)
                    or (prior > 1 and rpm < box.shift_down[0])
                ):
                    continue
                if n + 2 * GLIDE_SEGMENTS > len(edges.tails):
                    edges = first_edges(edges, n, 2 * len(edges.tails))
                gear, seconds, fuel, cost = prior, 0.0, 0.0, 0.0
                for k in range(min(GLIDE_SEGMENTS, intervals - start)):
                    i = start + k
                    gear = settle(car, box, gear, speed, pedal, able)
                    natural = free_end(car, box, road, i, speed, gear, pull)
                    if not isfinite(natural):
                        break
                    below = np.searchsorted(speeds, natural + 1e-9) - 1
                    for target in range(
                        max(below, 0), below + 1 if pull else below + 2
                    ):
                        if k == 0 or target >= count or (pull and target <= column):
                            continue
                        landing = speeds[target]
                        if (
                            not grid.allowed[i + 1, target]
                            or not may_arrive(car, grid, road, i, landing)
                            or landing * factors[gear] > highest_rpm(car)
                        ):
                            continue
                        done = ride(car, box, road, i, speed, landing, gear, False)
                        if (
                            done.spare < -1e-6
                            or done.brake < -1e-6 * car.inertial_mass
                            or done.brake > road.brake_capacity[i] + 1e-9
                            or seconds + done.duration > car.edge_time_limit
                            or not tyres_hold(
                                car,
                                road,
                                i,
                                speed,
                                landing,
                                gear,
                                done.drive,
                                done.brake,
                            )
                        ):
                            continue
                        n = put(
                            edges,
                            n,
                            start * size + (prior - 1) * count + column,
                            (i + 1) * size + (gear - 1) * count + target,
                            cost + _ride_cost(car, road, i, speed, landing, done),
                            seconds + done.duration,
                            fuel + done.fuel,
                            pedal,
                            0.0,
                            0.0,
                            k + 1,
                        )
                    if (
                        road.ends[i]
                        or grid.boundary[i + 1]
                        or natural < 1
                        or natural * factors[gear] > highest_rpm(car)
                    ):
                        break
                    done = ride(car, box, road, i, speed, natural, gear, not pull)
                    if not tyres_hold(
                        car, road, i, speed, natural, gear, done.drive, done.brake
                    ):
                        break
                    seconds += done.duration
                    fuel += done.fuel
                    cost += _ride_cost(car, road, i, speed, natural, done)
                    speed = natural
    return first_edges(edges, n, n)
