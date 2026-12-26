"""Every move of a vehicle with a clutch, compiled.

Nodes are a speed, a gear and whether the clutch is in. Two more kinds of node
only have edges out: rolling with the clutch open, and a launch at one engine
speed.
"""

from math import isfinite, isnan
from typing import NamedTuple

import numpy as np

from ..compiled import compiled, formula
from ..physics.driveline import gearbox_drag
from ..physics.engine import full_torque, operate
from .edges import Edges, edge_room, first_edges, put
from .manual_motion import (
    Clutch,
    engagement,
    natural_end,
    pulled_end,
    spin_up,
    stroke,
    through_shift,
)
from .motion import (
    GLIDE_SEGMENTS,
    STOP_SPEED,
    Grid,
    Machine,
    Move,
    Road,
    band_cost,
    governor,
    may_arrive,
    move_between,
    tyres_hold,
)
from .score import brake_cost, fuel_cost, lug_cost, rev_cost, time_cost, tip_in

MIN_ENGAGED_S = 0.35  # drive left in an interval that holds a whole gear shift
SHORT_M = 12  # a clutch may take longer to close than such an interval lasts


class Launch(NamedTuple):
    """How a vehicle may set off."""

    rpms: np.ndarray  # engine speeds to hold until the clutch closes
    max_accel: np.ndarray  # by engine speed


@formula
def in_gear(grid: Grid, gear: int, column: int) -> int:
    return (gear - 1) * len(grid.speeds) + column


@formula
def clutch_open(grid: Grid, gear: int, column: int) -> int:
    return (grid.gear_count + gear - 1) * len(grid.speeds) + column


@formula
def rolling(grid: Grid, gear: int, column: int) -> int:
    """Both clutch states can enter the same unpowered transition."""
    return (2 * grid.gear_count + gear - 1) * len(grid.speeds) + column


@formula
def launching(grid: Grid, option: int, column: int) -> int:
    return (3 * grid.gear_count + option) * len(grid.speeds) + column


@compiled
def segment(
    car: Machine,
    clutch: Clutch,
    launch: Launch,
    road: Road,
    grid: Grid,
    i: int,
    rows: np.ndarray,
    columns: np.ndarray,
    starting: bool,
) -> Edges:
    """Edges of one interval between some positions on the speed grid."""
    gears = grid.gear_count
    most = gears**2 + 4 * gears + len(launch.rpms)
    edges, n = edge_room(8 * most), 0
    for row in rows:
        for column in columns:
            v0, v1 = grid.speeds[row], grid.speeds[column]
            move = move_between(car, road, i, v0, v1)
            if not move.allowed:
                continue
            if n + most > len(edges.tails):
                edges = first_edges(edges, n, 2 * len(edges.tails))
            if move.force <= 0:
                n = _coast(car, clutch, road, grid, i, row, column, move, edges, n)
            for gear in range(1, gears + 1):
                n = _drive(
                    car, clutch, road, grid, i, row, column, move, gear, edges, n
                )
            if v1 >= v0 and move.force >= 0 and move.front >= 0:
                n = _launch(
                    car, launch, road, grid, i, row, column, move, starting, edges, n
                )
    if road.wait_s[i] > 0:
        wait_cost = time_cost(car.score, road.wait_s[i], 0.0)
        wait_cost += fuel_cost(car.score, road.wait_kg[i])
        for at in range(n):
            edges.costs[at] += wait_cost
            edges.time_s[at] += road.wait_s[i]
            edges.fuel_kg[at] += road.wait_kg[i]
    return first_edges(edges, n, n)


@formula
def _coast(
    car: Machine,
    clutch: Clutch,
    road: Road,
    grid: Grid,
    i: int,
    row: int,
    column: int,
    move: Move,
    edges: Edges,
    n: int,
) -> int:
    """Roll or brake with the clutch open, changing any number of gears."""
    score, duration, brake = car.score, move.duration, -move.force
    fuel = road.idle_flow[i] * duration
    cost = (
        move.base_cost
        + fuel_cost(score, fuel)
        + brake_cost(score, brake, road.brake_capacity[i], duration)
    )
    for gear in range(1, grid.gear_count + 1):
        for prior in range(1, grid.gear_count + 1):
            clicks = abs(gear - prior)
            if duration < clicks * clutch.click_time_s:
                continue
            n = put(
                edges,
                n,
                rolling(grid, prior, row),
                clutch_open(grid, gear, column),
                cost + clicks * score.shift_cost,
                duration,
                fuel,
                0.0,
                brake,
                0.0,
                1,
            )
    return n


@formula
def _drive(
    car: Machine,
    clutch: Clutch,
    road: Road,
    grid: Grid,
    i: int,
    row: int,
    column: int,
    move: Move,
    gear: int,
    edges: Edges,
    n: int,
) -> int:
    """End the interval in ``gear``, from the same one, a shift or a glide."""
    engine, score, density = car.engine, car.score, road.density[i]
    v0, duration, force = grid.speeds[row], move.duration, move.force
    ratio, factor = car.ratios[gear], car.rpm_factors[gear]
    first, last = v0 * factor, grid.speeds[column] * factor
    rpm = (first + last) / 2
    if max(first, last) > car.redline:
        return n
    if force > 0 and (first < engine.idle_rpm or (gear > 1 and rpm < car.pull_rpm)):
        return n
    crank = car.crank_inertia * ratio * move.acceleration + gearbox_drag(
        car.drag_nm, car.drag_nm_per_krpm, rpm
    )
    full = full_torque(engine, rpm, density) * governor(car, rpm)
    # The same gear, the clutch closing after a glide, and a shift up or down.
    for change in range(4):
        gliding, shifting = change == 1, change >= 2
        prior = (gear, 0, gear - 1, gear + 1)[change]
        if shifting and not 1 <= prior <= grid.gear_count:
            continue
        delay = work = 0.0
        if prior != gear:
            delay, work, _, _ = engagement(car, clutch, gear, v0, prior)
        engaged = max(0.0, duration - delay)
        if engaged <= 0:
            continue
        # Leave a complete engagement interval before another spatial control
        # boundary, especially near a standing start.
        if shifting and (first < car.pull_rpm or engaged < MIN_ENGAGED_S):
            continue
        share = engaged / duration
        needed = (force + work / road.length[i]) / share
        if needed > move.traction or (needed > 0 and move.front < 0):
            continue
        torque = (
            needed / ratio * (1 / car.efficiency if needed >= 0 else car.efficiency)
        )
        if abs(torque) > car.clutch_limit or torque + crank > full + 1e-9:
            continue
        shaft, load, flow = operate(engine, rpm, torque + crank, density)
        flow *= road.burn[i]
        wheel = shaft - crank
        drive = wheel * ratio * (car.efficiency if wheel >= 0 else 1 / car.efficiency)
        net_drive = drive * share - work / road.length[i]
        brake = max(0.0, net_drive - force)
        if (
            brake > road.brake_capacity[i] + 1e-9
            or drive > move.traction + 1e-9
            or abs(drive) > move.capacity + 1e-9
            or abs(wheel) > car.clutch_limit + 1e-9
            or (drive > 0 and move.front < 0)
        ):
            continue
        # Braking through re-engagement matches braking declutched and engaging
        # in the next interval, so omit it to bound the graph.
        if gliding and brake > 1e-9:
            continue
        fuel = flow * engaged + road.idle_flow[i] * min(duration, delay)
        cost = move.base_cost
        if prior != gear:
            # The throttle was closed for the shift or the glide.
            tip_cost, extra = tip_in(
                score, max(first, engine.idle_rpm), load, flow, engaged
            )
            fuel += extra
            cost += tip_cost + (score.shift_cost if shifting else score.clutch_cost)
        cost += (
            fuel_cost(score, fuel)
            + brake_cost(score, brake, road.brake_capacity[i], duration)
            + rev_cost(score, first, last, duration)
            + lug_cost(score, rpm, load, engaged)
        )
        tail = clutch_open(grid, gear, row) if gliding else in_gear(grid, prior, row)
        n = put(
            edges,
            n,
            tail,
            in_gear(grid, gear, column),
            cost,
            duration,
            fuel,
            load,
            brake,
            net_drive,
            1,
        )
    return n


@formula
def _launch(
    car: Machine,
    launch: Launch,
    road: Road,
    grid: Grid,
    i: int,
    row: int,
    column: int,
    move: Move,
    starting: bool,
    edges: Edges,
    n: int,
) -> int:
    """Hold the selected launch RPM until wheel and crank speeds match."""
    engine, score, density = car.engine, car.score, road.density[i]
    v0, v1, travel = grid.speeds[row], grid.speeds[column], move.duration
    ratio, factor = car.ratios[1], car.rpm_factors[1]
    # The gearbox still turns slowly here: its drag takes the low-speed value.
    demand = move.force / (ratio * car.efficiency) + car.drag_nm
    locked_demand = demand + car.crank_inertia * ratio * move.acceleration
    if (
        move.force > move.traction
        or demand > car.clutch_limit
        or move.acceleration > car.launch_max_accel
        or v1 * factor > car.redline
    ):
        return n
    for option in range(len(launch.rpms)):
        rpm = launch.rpms[option]
        lock = rpm / factor
        if v0 >= lock or move.acceleration > launch.max_accel[option]:
            continue
        if demand > full_torque(engine, rpm, density):
            continue
        locks = v1 > lock
        locked_rpm = max(rpm, (lock + v1) * factor / 2)
        if locks and locked_demand > full_torque(engine, locked_rpm, density):
            continue
        slip = travel * (lock - v0) / (v1 - v0) if locks else travel
        _, load, flow = operate(engine, rpm, demand, density)
        flow *= road.burn[i]
        fuel, elapsed = flow * slip, travel
        if locks:
            locked_flow = operate(engine, locked_rpm, locked_demand, density)[2]
            fuel += locked_flow * road.burn[i] * (travel - slip)
        # The throttle opens once, as the launch leaves rest.
        opening = load if starting or v0 <= STOP_SPEED + 1e-9 else 0.0
        tip_cost, extra = tip_in(score, rpm, opening, flow, travel)
        fuel += extra
        tracking = band_cost(car, road, i, v0, v1, travel)
        if starting:
            rev_time, rev_fuel = spin_up(car, rpm, density)
            elapsed += rev_time
            fuel += rev_fuel * road.burn[i]
            tracking += band_cost(car, road, i, v0, v0, rev_time)
        cost = (
            time_cost(score, elapsed, tracking)
            + fuel_cost(score, fuel)
            + rev_cost(score, rpm, max(rpm, v1 * factor), travel)
            + lug_cost(score, rpm, load, slip)
            + tip_cost
        )
        slipping = launching(grid, option, column)
        head = slipping if v1 < lock else in_gear(grid, 1, column)
        n = put(
            edges,
            n,
            launching(grid, option, row),
            head,
            cost,
            elapsed,
            fuel,
            load,
            0.0,
            move.force,
            1,
        )
    return n


@formula
def _turns(car: Machine, speed: float, mode: int, lowest: float) -> bool:
    """Whether the engine may turn at this speed in this mode."""
    rpm = speed * car.rpm_factors[mode]
    return mode == 0 or lowest <= rpm <= car.redline


@compiled
def held_edges(
    car: Machine,
    clutch: Clutch,
    road: Road,
    grid: Grid,
    first: int,
    last: int,
    pull: bool,
) -> Edges:
    """Glides or, with ``pull``, full throttle over several intervals."""
    speeds, size, gears = grid.speeds, grid.layer_size, grid.gear_count
    count, intervals = len(speeds), len(road.length)
    lowest = car.pull_rpm if pull else car.engine.idle_rpm
    load = 1.0 if pull else 0.0
    most = 4 * gears * GLIDE_SEGMENTS
    edges, n = edge_room(16 * most), 0
    for start in range(first, last):
        for mode in range(1 if pull else 0, gears + 1):
            for column in range(count):
                speed = speeds[column]
                if (
                    not grid.allowed[start, column]
                    or speed < 1
                    or not _turns(car, speed, mode, lowest)
                ):
                    continue
                if n + most > len(edges.tails):
                    edges = first_edges(edges, n, 2 * len(edges.tails))
                seconds = fuel = cost = 0.0
                for k in range(min(GLIDE_SEGMENTS, intervals - start)):
                    i = start + k
                    if pull:
                        natural = pulled_end(car, road, i, speed, mode, 0.0, 0.0)
                    else:
                        natural = natural_end(car, road, i, speed, mode)
                    if isnan(natural):
                        break
                    below = np.searchsorted(speeds, natural + 1e-9) - 1
                    # Only an engine can lift the end speed.
                    highest = below + 1 if mode and not pull else below
                    for target in range(max(below, 0), highest + 1):
                        # A pull that gains nothing is a cruise.
                        if k == 0 or target >= count or (pull and target <= column):
                            continue
                        landing = speeds[target]
                        if (
                            not grid.allowed[i + 1, target]
                            or not may_arrive(car, grid, road, i, landing)
                            or not _turns(car, landing, mode, lowest)
                        ):
                            continue
                        done = stroke(
                            car, road, i, speed, landing, mode, False, 0.0, 0.0
                        )
                        if (
                            done.brake < -1e-7
                            or done.brake > road.brake_capacity[i] + 1e-9
                            or seconds + done.duration > car.edge_time_limit
                            or not tyres_hold(
                                car,
                                road,
                                i,
                                speed,
                                landing,
                                mode,
                                done.drive,
                                done.brake,
                            )
                        ):
                            continue
                        total = (
                            cost + done.cost,
                            seconds + done.duration,
                            fuel + done.fuel,
                        )
                        for gear in range(mode or 1, (mode or gears) + 1):
                            tail, head = (
                                (
                                    in_gear(grid, gear, column),
                                    in_gear(grid, gear, target),
                                )
                                if mode
                                else (
                                    rolling(grid, gear, column),
                                    clutch_open(grid, gear, target),
                                )
                            )
                            n = put(
                                edges,
                                n,
                                start * size + tail,
                                (i + 1) * size + head,
                                *total,
                                load,
                                0.0,
                                0.0,
                                k + 1,
                            )
                        if mode == 0 and road.length[start] <= SHORT_M:
                            n = _spanning_shifts(
                                car,
                                clutch,
                                road,
                                grid,
                                start,
                                k + 1,
                                column,
                                target,
                                *total,
                                done.duration,
                                done.brake,
                                edges,
                                n,
                            )
                    if (
                        road.ends[i]
                        or grid.boundary[i + 1]
                        or natural < 1
                        or not _turns(car, natural, mode, lowest)
                    ):
                        break
                    done = stroke(
                        car, road, i, speed, natural, mode, not pull, 0.0, 0.0
                    )
                    if not tyres_hold(
                        car, road, i, speed, natural, mode, done.drive, done.brake
                    ):
                        break
                    seconds += done.duration
                    fuel += done.fuel
                    cost += done.cost
                    speed = natural
    return first_edges(edges, n, n)


@formula
def _spanning_shifts(
    car: Machine,
    clutch: Clutch,
    road: Road,
    grid: Grid,
    start: int,
    span: int,
    column: int,
    target: int,
    cost: float,
    seconds: float,
    fuel: float,
    last_time: float,
    brake: float,
    edges: Edges,
    n: int,
) -> int:
    """Finish an open-clutch synchronization after several short intervals."""
    size, score = grid.layer_size, car.score
    begin, end = grid.speeds[column], grid.speeds[target]
    first_time = road.length[start] / max(begin, 0.1)
    for gear in range(1, grid.gear_count + 1):
        delay, work, _, _ = engagement(car, clutch, gear, end, 0)
        factor = car.rpm_factors[gear]
        if not car.pull_rpm <= end * factor <= car.redline:
            continue
        if begin * factor < car.engine.idle_rpm:
            continue
        # The wheel supplies the synchronization work in the final interval.
        # Keep only landings with enough natural deceleration to pay for it.
        if brake * road.length[start + span - 1] < work - 1e-9:
            continue
        for prior in range(max(1, gear - 1), min(grid.gear_count, gear + 1) + 1):
            changing = prior != gear
            deadline = delay + (clutch.click_time_s if changing else 0.0)
            shift_cost = score.shift_cost if changing else 0.0
            if not max(first_time, seconds - last_time) < deadline <= seconds:
                continue
            n = put(
                edges,
                n,
                start * size + rolling(grid, prior, column),
                (start + span) * size + in_gear(grid, gear, target),
                cost + score.clutch_cost + shift_cost,
                seconds,
                fuel,
                0.0,
                0.0,
                0.0,
                -span,
            )
    return n


@compiled
def shift_edges(
    car: Machine, clutch: Clutch, road: Road, grid: Grid, first: int, last: int
) -> Edges:
    """Shifts to the next gear up or down that outlast their first interval.

    The vehicle rolls until the clutch closes, then drives to any speed on the
    grid by the end of that interval or, after full throttle, the next.
    """
    edges, n = edge_room(1024), 0
    for start in range(first, last):
        for gear in range(1, grid.gear_count + 1):
            for prior in (gear - 1, gear + 1):
                if not 1 <= prior <= grid.gear_count:
                    continue
                for column in np.flatnonzero(grid.allowed[start]):
                    speed = grid.speeds[column]
                    before = speed * car.rpm_factors[prior]
                    after = speed * car.rpm_factors[gear]
                    if (
                        speed < 1
                        or min(before, after) < car.pull_rpm
                        or max(before, after) > car.redline
                    ):
                        continue
                    delay, work, _, _ = engagement(car, clutch, gear, speed, prior)
                    # A longer interval holds the whole shift: see ``_drive``.
                    if road.length[start] >= speed * (delay + MIN_ENGAGED_S):
                        continue
                    edges, n = _long_shift(
                        car,
                        road,
                        grid,
                        start,
                        column,
                        prior,
                        gear,
                        delay,
                        work,
                        edges,
                        n,
                    )
    return first_edges(edges, n, n)


@compiled
def _long_shift(
    car: Machine,
    road: Road,
    grid: Grid,
    start: int,
    column: int,
    prior: int,
    gear: int,
    gap: float,
    work: float,
    edges: Edges,
    n: int,
) -> tuple[Edges, int]:
    """Follow one shift, with ``gap`` seconds left before the clutch closes."""
    speeds, size = grid.speeds, grid.layer_size
    speed = speeds[column]
    seconds, fuel, cost = 0.0, 0.0, car.score.shift_cost
    for i in range(start, min(start + GLIDE_SEGMENTS, len(road.length))):
        closes, reached, coasted = through_shift(car, road, i, speed, gear, gap, work)
        if i > start and closes and isfinite(reached):
            # Every grid speed from rolling on to full throttle.
            low = np.searchsorted(speeds, coasted)
            high = np.searchsorted(speeds, reached + 1e-9)
            for target in range(low, high):
                landing = speeds[target]
                if (
                    not grid.allowed[i + 1, target]
                    or landing < 1
                    or landing * car.rpm_factors[gear] > car.redline
                    or (road.ends[i] and not may_arrive(car, grid, road, i, landing))
                ):
                    continue
                done = stroke(car, road, i, speed, landing, gear, False, gap, work)
                share = 1 - gap / done.duration
                pushing = (done.drive + work / road.length[i]) / share
                if (
                    # Brakes would only waste the power.
                    abs(done.brake) > 1e-6 * car.inertial_mass
                    or seconds + done.duration > car.edge_time_limit
                    or not tyres_hold(
                        car, road, i, speed, landing, gear, pushing, done.brake
                    )
                ):
                    continue
                if n == len(edges.tails):
                    edges = first_edges(edges, n, 2 * n)
                n = put(
                    edges,
                    n,
                    start * size + in_gear(grid, prior, column),
                    (i + 1) * size + in_gear(grid, gear, target),
                    cost + done.cost,
                    seconds + done.duration,
                    fuel + done.fuel,
                    done.load,
                    0.0,
                    0.0,
                    i - start + 1,
                )
        if (
            road.ends[i]
            or grid.boundary[i + 1]
            or not isfinite(reached)
            or reached < 1
            or gap <= 0
        ):
            break
        if closes:
            done = stroke(car, road, i, speed, reached, gear, False, gap, work)
            share = max(1 - gap / done.duration, 1e-9)
            pushing = (done.drive + work / road.length[i]) / share
        else:
            done = stroke(car, road, i, speed, reached, 0, False, 0.0, 0.0)
            pushing = done.drive
        mode = gear if closes else 0
        if not tyres_hold(car, road, i, speed, reached, mode, pushing, done.brake):
            break
        seconds += done.duration
        fuel += done.fuel
        cost += done.cost
        gap = 0.0 if closes else gap - done.duration
        work = 0.0 if closes else work
        speed = reached
    return edges, n
