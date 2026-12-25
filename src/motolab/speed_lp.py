"""Continuous speeds for a graph plan's gear and clutch sequence, as an LP.

The graph optimizer works on a speed grid, which long routes must coarsen to
stay within memory. With the graph's gear, clutch and fuel-cut choice fixed
for every interval, the rest of the route problem is linear in squared speed
(kinetic energy), forces and time, like economic dispatch once the units are
committed. Fuel is a fitted convex max of planes; the full-load force and
travel time are approximated conservatively. The continuous plan is replayed
through the exact physics and kept only if it beats the graph plan.
"""

from collections.abc import Callable
from dataclasses import dataclass, field
from time import perf_counter
from typing import TYPE_CHECKING, Any

import numpy as np
from ortools.linear_solver import pywraplp

from .domain import RPM_TO_RAD_S, Band
from .physics import AIR_REFERENCE

if TYPE_CHECKING:
    from .optimizer import PlanRow, RouteModel

FREEZE_SPEED = 3.0  # m/s. Launches and stops below this keep the graph plan.
SYNC_DELAY_S = 0.5  # Typical clutch re-engagement time, for idle fuel.
SHIFT_MIN_S = 1.0  # Shortest interval that can contain a gear change.
LP_TIME_LIMIT_S = 120

Line = tuple[float, float]  # slope and offset


@dataclass
class GearFit:
    """Piecewise-linear engine and drivetrain model of one gear and air density.

    Forces are engine forces at the wheel, before crank inertia. ``fuel``
    holds planes (a, b, c) with fuel per metre in mg ≥ a·F + b·u + c, where u
    is the squared speed. ``upper`` holds lines (b, c) with F ≤ b·u + c.
    """

    u_low: float
    u_high: float
    peak: float
    floor: float
    upper: list = field(default_factory=list)
    fuel: list = field(default_factory=list)
    motoring: list = field(default_factory=list)
    u_cut: float | None = None
    fuel_error: float = 0.0


def _chords(x: np.ndarray, y: np.ndarray, knots: np.ndarray) -> list[Line]:
    """Lines through consecutive knots of a sampled curve."""
    points = np.interp(knots, x, y)
    return [
        ((y1 - y0) / (x1 - x0), y0 - (y1 - y0) / (x1 - x0) * x0)
        for x0, x1, y0, y1 in zip(knots, knots[1:], points, points[1:])
    ]


def _upper_lines(x: np.ndarray, y: np.ndarray, pieces=8) -> list[Line]:
    """Lines whose minimum never exceeds the sampled curve."""
    lines = _chords(x, y, np.linspace(x[0], x[-1], pieces + 1))
    envelope = np.min([b * x + c for b, c in lines], axis=0)
    excess = max(0.0, float(np.max(envelope - y)))
    return [(b, c - excess) for b, c in lines]


def _convex_chords(
    function: Callable[[np.ndarray], np.ndarray], knots: np.ndarray
) -> list[Line]:
    """Chords of a convex function between consecutive knots.

    Each chord lies above the curve on its own interval and below it outside,
    so their maximum bounds the curve from above with only local error.
    """
    return _chords(knots, function(knots), knots)


def _lower_hull(x: np.ndarray, y: np.ndarray) -> list[Line]:
    """Lines of the lower convex hull of sampled points."""
    hull = []
    for point in zip(x, y):
        while len(hull) >= 2:
            (x0, y0), (x1, y1) = hull[-2], hull[-1]
            if (x1 - x0) * (point[1] - y0) - (y1 - y0) * (point[0] - x0) <= 0:
                hull.pop()
            else:
                break
        hull.append(point)
    return [
        ((y1 - y0) / (x1 - x0), y0 - (y1 - y0) / (x1 - x0) * x0)
        for (x0, y0), (x1, y1) in zip(hull, hull[1:])
        if x1 > x0
    ]


def _max_affine(
    columns: np.ndarray, target: np.ndarray, labels: np.ndarray, iterations=60
) -> np.ndarray:
    """Least-squares fit of a convex max of planes (Magnani and Boyd).

    Alternates between fitting each plane to its points and reassigning
    every point to the plane that is highest there.
    """
    planes = np.zeros((labels.max() + 1, columns.shape[1]))
    for _ in range(iterations):
        for k in range(len(planes)):
            members = labels == k
            if members.sum() > columns.shape[1]:
                planes[k] = np.linalg.lstsq(
                    columns[members], target[members], rcond=None
                )[0]
        reassigned = np.argmax(columns @ planes.T, axis=1)
        if np.array_equal(reassigned, labels):
            break
        labels = reassigned
    return planes


def _best_planes(
    columns: np.ndarray, target: np.ndarray, load: np.ndarray, seed=0
) -> tuple[list[tuple[float, ...]], float]:
    """Best of several max-affine fits, scored on the operating loads.

    The fit has local optima, so several plane counts and starts are tried.
    Returns the planes and the mean relative error in the operating range.
    """
    random = np.random.default_rng(seed)
    operating = load >= 0.15
    best, best_score = None, np.inf
    for count in (6, 7, 8, 9, 10):
        starts = [
            np.where(
                load <= 1e-9,
                0,
                np.minimum(1 + (load - 0.15) / 0.85 * (count - 1), count - 1),
            ).astype(int)
        ]
        starts += [random.integers(0, count, len(load)) for _ in range(8)]
        for start in starts:
            planes = _max_affine(columns, target, start)
            error = np.abs(np.max(columns @ planes.T, axis=1) - target) / target
            score = error[operating].mean() + 0.5 * error[~operating].mean()
            if score < best_score:
                best, best_score = planes, score
                best_error = float(error[operating].mean())
    return [tuple(plane) for plane in best], best_error


def _fit_gear(model: "RouteModel", gear: int, density: float) -> GearFit:
    """Fit one gear's force limits and fuel planes at an air density."""
    vehicle, engine = model.vehicle, model.engine
    spec = vehicle.engine
    efficiency = vehicle.drivetrain.efficiency
    ratio = model.wheel_torque_ratios[gear - 1]
    factor = model.rpm_factors[gear - 1]
    v_low = 1.15 * spec.idle_rpm / factor
    v_high = spec.redline_rpm / factor
    speeds = np.linspace(v_low, v_high, 48)
    rpm = speeds * factor
    closed, full = engine.limits(rpm, density)
    governor = np.clip((spec.redline_rpm - rpm) / 150, 0, 1)
    full = full * governor
    full_force = full * ratio * efficiency
    fit = GearFit(
        u_low=(v_low * 1.002) ** 2,
        u_high=(v_high * 0.998) ** 2,
        peak=float(np.max(full_force)),
        floor=float(np.min(closed) * ratio / efficiency),
    )
    fit.upper = _upper_lines(speeds**2, full_force)

    # Fuel per metre as a convex max of planes in (force, squared speed),
    # fitted over the operating range and closed throttle. Below about 15%
    # load the mixture enrichment is not convex; those points are left out.
    loads = np.linspace(0, 1, 41)
    torque = closed[:, None] + loads[None, :] * (full - closed)[:, None]
    _, load, flow = engine.operate(rpm[:, None], torque, density)
    force = torque * ratio * np.where(torque >= 0, efficiency, 1 / efficiency)
    squared = np.broadcast_to((speeds**2)[:, None], force.shape)
    per_metre = flow / speeds[:, None] * 1e6
    columns = np.c_[force.ravel(), squared.ravel(), np.ones(force.size)]
    target, band = per_metre.ravel(), load.ravel()
    used = (band >= 0.15) | (band <= 1e-9)
    fit.fuel, fit.fuel_error = _best_planes(columns[used], target[used], band[used])

    cutoff = engine.fuel_cut_rpm
    if cutoff is not None and cutoff < spec.redline_rpm:
        cut = speeds * factor >= cutoff
        if cut.sum() >= 2:
            motoring, _, _ = engine.operate(rpm[cut], -1e9, density)
            mot_force = motoring * ratio / efficiency
            fit.motoring = _upper_lines(speeds[cut] ** 2, mot_force, pieces=4)
            fit.u_cut = float(speeds[cut][0] ** 2)
    return fit


def _band_penalty(
    model: "RouteModel", length: float, band: Band, grid: np.ndarray
) -> list[Line]:
    """Lower convex hull of the time-weighted speed-band penalty versus u."""
    lower, target, upper = band
    speed = np.sqrt(grid)
    settings = model.settings
    below = np.maximum(0, lower - speed) ** 2
    above = np.maximum(0, speed - upper) ** 2
    # A missing average adds no tracking penalty.
    deviation = (
        0.0
        if target is None
        else np.maximum(
            0,
            abs(np.clip(speed, lower, upper) - target)
            - target * settings.reference_deadband,
        )
        ** 2
    )
    cost = (
        length
        / speed
        / 100
        * (
            settings.below_weight * below
            + settings.above_weight * above
            + settings.reference_weight * deviation
        )
    )
    return _lower_hull(grid, cost)


_FITS = {}


def _cached_fit(model: "RouteModel", gear: int, group: float) -> GearFit:
    """Fit per vehicle, gear and air-density group, reused across runs."""
    key = (
        model.vehicle.model_dump_json(),
        model.curve.points,
        gear,
        float(group),
    )
    if key not in _FITS:
        if len(_FITS) > 256:
            _FITS.clear()
        _FITS[key] = _fit_gear(model, gear, group * AIR_REFERENCE)
    return _FITS[key]


@dataclass
class Refinement:
    rows: list
    cost: float
    info: dict


def refine(
    model: "RouteModel",
    rows: "list[PlanRow]",
    graph_cost: float,
    time_penalty: tuple[np.ndarray, np.ndarray] | None,
    time_limit_s: float = LP_TIME_LIMIT_S,
) -> tuple[Refinement | None, dict[str, Any]]:
    """Optimize continuous speeds for the graph plan's gear and clutch sequence.

    Each interval keeps the graph's mode (declutched, a gear, or a gear under
    fuel cut), so the problem is a linear program: squared speed per station,
    drive and brake force and time per interval. The result is replayed
    through the exact physics and returned only if it beats the graph plan.
    Returns (Refinement or None, info).
    """
    started = perf_counter()
    count = len(model.segments)
    info = {"name": "GLOP linear program", "intervals": count}
    solver = pywraplp.Solver.CreateSolver("GLOP")
    if solver is None:
        info["detail"] = "The OR-Tools package did not provide GLOP."
        return None, info
    solver.SetTimeLimit(int(time_limit_s * 1000))
    infinity = solver.infinity()
    vehicle, engine = model.vehicle, model.vehicle.engine
    speeds_max = float(model.speeds[-1])
    u_max = speeds_max**2
    groups = np.round(model.road["density"] / AIR_REFERENCE, 2)
    idle_mg = model.road["idle_flow"] * 1e6
    graph_speed = [rows[0].v0] + [row.v1 for row in rows]
    injected = model.engine.injected

    def mode(row: "PlanRow") -> tuple[int, bool] | None:
        """Engine mode: None declutched, or (gear, fuel cut)."""
        if row.gear < 0:
            return None
        return row.gear, injected and row.fuel_kg == 0

    # Stations: squared speed u, and speed v ≤ √u from _chords of the root.
    u = [solver.NumVar(0.0, u_max, f"u{i}") for i in range(count + 1)]
    v = [solver.NumVar(0.0, speeds_max, f"v{i}") for i in range(count + 1)]
    root_knots = np.r_[0.0, np.geomspace(0.25, u_max, 28)]
    root_lines = _chords(root_knots, np.sqrt(root_knots), root_knots)
    for i in range(count + 1):
        for b, c in root_lines:
            solver.Add(v[i] <= b * u[i] + c)
    solver.Add(u[0] == model.settings.start_speed_mps**2)
    if model.settings.finish == "stop":
        solver.Add(u[count] == graph_speed[-1] ** 2)
    else:
        solver.Add(u[count] >= (model.finish_min + 1e-4) ** 2)

    time_lines = _convex_chords(
        lambda x: 1 / x, np.geomspace(0.5, speeds_max * 1.01, 40)
    )
    u_grid = np.linspace(1.0, u_max, 400)
    mass = model.inertial_mass
    objective = solver.Objective()
    times, fuels = [], []

    for k, row in enumerate(rows):
        length = float(model.road["length"][k])
        time = solver.NumVar(0.0, model.time_limit_s, f"t{k}")
        fuel = solver.NumVar(0.0, infinity, f"f{k}")
        times.append(time)
        fuels.append(fuel)
        if (
            min(row.v0, row.v1) < FREEZE_SPEED
            or model.road["curvature"][k] > 0
            or model.launch_option(row.previous_gear) is not None
            or row.phase
        ):
            # Launches and stops keep the graph's speeds, time and fuel.
            solver.Add(u[k] == row.v0**2)
            solver.Add(u[k + 1] == row.v1**2)
            solver.Add(time == row.time_s)
            solver.Add(fuel == row.fuel_kg * 1e6)
            continue
        mean_u = 0.5 * (u[k] + u[k + 1])
        mean_v = 0.5 * (v[k] + v[k + 1])
        acceleration = (u[k + 1] - u[k]) * (1 / (2 * length))
        for b, c in time_lines:
            solver.Add(time >= length * (b * mean_v + c))

        # Road loads. Drag on the mean of squared speeds never understates the
        # squared mean speed; wind is linearized about the graph speed.
        drag = float(model.road["drag"][k])
        wind = float(model.road["headwind"][k])
        reference = max(1.0, 0.5 * (graph_speed[k] ** 2 + graph_speed[k + 1] ** 2))
        if wind >= 0:  # A tangent of √u lies above √u.
            mean_speed = np.sqrt(reference) + (mean_u - reference) / (
                2 * np.sqrt(reference)
            )
        else:  # A chord of √u over half to double the reference lies below.
            low, high = reference / 2, reference * 2
            slope = (np.sqrt(high) - np.sqrt(low)) / (high - low)
            mean_speed = np.sqrt(low) + slope * (mean_u - low)
        resist = float(model.road["resist"][k]) + drag * (
            mean_u + 2 * wind * mean_speed + wind**2
        )
        brake_capacity = float(model.road["brake_capacity"][k])
        brake = solver.NumVar(0.0, brake_capacity, f"B{k}")
        brake_penalty = solver.NumVar(0.0, infinity, f"bp{k}")
        force_knots = np.r_[
            0.0, np.linspace(model.brake_threshold * brake_capacity, brake_capacity, 9)
        ]
        # GLOP uses the graph interval's duration. Replay evaluates the cost
        # with the actual refined duration before accepting a new plan.
        for slope, intercept in _convex_chords(
            lambda force: model.brake_cost(force, brake_capacity, row.time_s),
            force_knots,
        ):
            solver.Add(brake_penalty >= slope * brake + intercept)
        objective.SetCoefficient(brake_penalty, 1.0)
        idle = float(idle_mg[k])
        current = mode(row)
        if current is None:
            solver.Add(mass * acceleration + resist == -brake)
            solver.Add(fuel >= idle * time)
            clicks = abs(abs(row.previous_gear) - abs(row.gear))
            if clicks:
                solver.Add(time >= clicks * vehicle.drivetrain.click_time_s)
        else:
            gear, cut = current
            fit = _cached_fit(model, gear, groups[k])
            factor = float(model.rpm_factors[gear - 1])
            ratio = float(model.wheel_torque_ratios[gear - 1])
            for end in (u[k], u[k + 1]):
                solver.Add(end >= fit.u_low)
                solver.Add(end <= fit.u_high)
            force = solver.NumVar(1.5 * fit.floor, fit.peak, f"F{k}")
            inertia = model.crank_inertia * ratio**2 * vehicle.drivetrain.efficiency
            crank = inertia * acceleration
            previous = row.previous_gear
            engaging = previous != gear
            work = 0.0
            if engaging:
                # Work to spin the crank to gearbox speed, from idle or a shift.
                omega = factor * RPM_TO_RAD_S
                work = solver.NumVar(0.0, infinity, f"W{k}")
                solver.Add(
                    work
                    >= model.crank_inertia * omega**2 * u[k]
                    - model.crank_inertia
                    * omega
                    * engine.idle_rpm
                    * RPM_TO_RAD_S
                    * v[k]
                )
                # Drive is lost while the clutch re-engages: the delay's share of
                # the interval, at a pessimistic speed, times the peak force.
                quick = 1.2 * max(graph_speed[k], graph_speed[k + 1], 1.0)
                sync = vehicle.drivetrain.clutch_engage_s + min(
                    0.45,
                    model.crank_inertia
                    * abs(quick * omega - engine.idle_rpm * RPM_TO_RAD_S)
                    / model.clutch_torque_limit,
                )
                delay = sync + (
                    vehicle.drivetrain.shift_time_s if previous > 0 else 0.0
                )
                lost = min(1.0, delay * quick / length) * fit.peak
                if previous > 0:
                    solver.Add(time >= SHIFT_MIN_S)
                else:
                    solver.Add(brake == 0)  # The graph omits braking re-engagements.
            else:
                lost = 0.0
            solver.Add(
                mass * acceleration + resist + crank + work * (1 / length)
                == force - brake
            )
            chassis = vehicle.chassis
            normal = float(model.road["normal"][k])
            grade = float(model.segments[k][1].grade_n)
            transfer = (
                (model.mass * acceleration + grade)
                * chassis.cg_height_m
                / chassis.wheelbase_m
            )
            solver.Add(transfer <= normal * (1 - chassis.rear_share))
            solver.Add(
                force - crank
                <= chassis.grip_coefficient
                * model.road["grip_scale"][k]
                * chassis.driven_load_n(normal, transfer)
            )
            solver.Add(
                force - crank
                <= model.clutch_torque_limit * ratio * vehicle.drivetrain.efficiency
            )
            if cut:
                solver.Add(mean_u >= fit.u_cut)
                for b, c in fit.motoring:
                    solver.Add(force <= b * mean_u + c)
            else:
                for b, c in fit.upper:
                    solver.Add(force <= b * mean_u + c - lost)
                delay_fuel = idle * SYNC_DELAY_S if engaging else 0.0
                for a, b, c in fit.fuel:
                    solver.Add(
                        fuel >= length * (a * force + b * mean_u + c) + delay_fuel
                    )
                solver.Add(fuel >= idle * time)

        band = model.segments[k][3]
        if band:
            penalty = solver.NumVar(0.0, infinity, f"p{k}")
            for b, c in _band_penalty(model, length, band, u_grid):
                solver.Add(penalty >= b * mean_u + c)
            objective.SetCoefficient(penalty, 1 / model.time_scale)
        objective.SetCoefficient(fuel, model.fuel_weight * 1e-6 / model.fuel_scale)
        objective.SetCoefficient(time, model.time_weight / model.time_scale)

    elapsed = sum(times)
    solver.Add(elapsed <= model.time_limit_s)
    if model.initial_fuel < float("inf"):
        solver.Add(sum(fuels) <= model.initial_fuel * 1e6)
    if time_penalty is not None:
        lateness = solver.NumVar(0.0, infinity, "lateness")
        objective.SetCoefficient(lateness, 1)
        for slope, offset in zip(*time_penalty, strict=True):
            solver.Add(lateness >= slope * elapsed + offset)
    objective.SetMinimization()

    status = solver.Solve()
    info["solve_s"] = round(perf_counter() - started, 2)
    info["graph_objective"] = graph_cost
    if status != pywraplp.Solver.OPTIMAL:
        info["detail"] = "The linear program found no plan, so the grid plan was kept."
        return None, info

    # Replay the continuous plan through the exact physics.
    plan, total = [], 0.0
    for k, row in enumerate(rows):
        if row.phase:
            plan.append(row)
            total += row.phase.cost
            continue
        start_speed = plan[-1].v1 if plan else model.settings.start_speed_mps
        end_speed = float(np.sqrt(max(u[k + 1].solution_value(), 0.0)))
        if k + 1 == count and model.settings.finish == "stop":
            end_speed = graph_speed[-1]
        result = model.replay(k, start_speed, end_speed, row.previous_gear, row.gear)
        if result is None:
            info["detail"] = (
                f"The continuous plan failed the exact physics check at "
                f"{model.stations[k]:.0f} m, so the grid plan was kept."
            )
            return None, info
        plan.append(result[0])
        total += result[1]
    seconds = sum(row.time_s for row in plan)
    if (
        seconds > model.time_limit_s + 1e-6
        or sum(row.fuel_kg for row in plan) > model.initial_fuel
    ):
        info["detail"] = (
            "The continuous plan broke a time or fuel limit in exact replay."
        )
        return None, info
    if time_penalty is not None:
        slopes, offsets = time_penalty
        total += float(np.max(slopes * seconds + offsets))
    info["replayed_objective"] = total
    if total >= graph_cost - 1e-9:
        info["detail"] = "Continuous speeds did not improve on the grid plan."
        return None, info
    return Refinement(plan, total, info), info
