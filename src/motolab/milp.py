"""Continuous-speed refinement of a graph plan as a mixed-integer linear program.

The graph optimizer works on a speed grid. This module rebuilds the same
route problem with continuous kinetic energy per station, continuous drive
and brake forces, and binary gear and clutch states, much like unit
commitment with storage: kinetic energy is the store, the engine is the
generator and declutching switches it to idle.

Nonlinear physics become piecewise-linear constraints fitted from the exact
engine and road model. Fits that decide feasibility are conservative: the
full-load force is never overestimated and travel time never underestimated.
The solver starts from the graph plan. Its result is replayed through the
exact physics, and the caller keeps it only if it beats the graph plan.
"""

from dataclasses import dataclass, field
from time import perf_counter

import numpy as np
from ortools.linear_solver import pywraplp

from .domain import RPM_TO_RAD_S
from .physics import AIR_REFERENCE

MAX_INTERVALS = 600  # Larger routes keep the graph plan; see the model notes.
FREEZE_SPEED = 3.0  # m/s. Launches and stops below this keep the graph plan.
SYNC_DELAY_S = 0.5  # Typical clutch re-engagement time, for idle fuel.
SHIFT_MIN_S = 1.0  # Shortest interval that can contain a gear change.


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


def chords(x, y, knots):
    """Lines through consecutive knots of a sampled curve."""
    points = np.interp(knots, x, y)
    return [
        ((y1 - y0) / (x1 - x0), y0 - (y1 - y0) / (x1 - x0) * x0)
        for x0, x1, y0, y1 in zip(knots, knots[1:], points, points[1:])
    ]


def upper_lines(x, y, pieces=8):
    """Lines whose minimum never exceeds the sampled curve."""
    lines = chords(x, y, np.linspace(x[0], x[-1], pieces + 1))
    envelope = np.min([b * x + c for b, c in lines], axis=0)
    excess = max(0.0, float(np.max(envelope - y)))
    return [(b, c - excess) for b, c in lines]


def convex_chords(function, knots):
    """Chords of a convex function between consecutive knots.

    Each chord lies above the curve on its own interval and below it outside,
    so their maximum bounds the curve from above with only local error.
    """
    return chords(knots, function(knots), knots)


def lower_hull(x, y):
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


def max_affine(columns, target, labels, iterations=60):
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


def best_planes(columns, target, load, seed=0):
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
            planes = max_affine(columns, target, start)
            error = np.abs(np.max(columns @ planes.T, axis=1) - target) / target
            score = error[operating].mean() + 0.5 * error[~operating].mean()
            if score < best_score:
                best, best_score = planes, score
                best_error = float(error[operating].mean())
    return [tuple(plane) for plane in best], best_error


def fit_gear(model, gear, density):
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
    fit.upper = upper_lines(speeds**2, full_force)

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
    fit.fuel, fit.fuel_error = best_planes(columns[used], target[used], band[used])

    cutoff = getattr(spec.fuel_system, "fuel_cut_rpm", None)
    if engine.injected and cutoff is not None and cutoff < spec.redline_rpm:
        cut = speeds * factor >= cutoff
        if cut.sum() >= 2:
            motoring, _, _ = engine.operate(rpm[cut], -1e9, density)
            mot_force = motoring * ratio / efficiency
            fit.motoring = upper_lines(speeds[cut] ** 2, mot_force, pieces=4)
            fit.u_cut = float(speeds[cut][0] ** 2)
    return fit


def band_penalty(model, length, band, grid):
    """Lower convex hull of the time-weighted speed-band penalty versus u."""
    lower, target, upper = band
    speed = np.sqrt(grid)
    settings = model.settings
    below = np.maximum(0, lower - speed) ** 2
    above = np.maximum(0, speed - upper) ** 2
    deviation = (np.clip(speed, lower, upper) - target) ** 2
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
    return lower_hull(grid, cost)


@dataclass
class Refinement:
    rows: list
    cost: float
    info: dict


def refine(model, rows, graph_cost, time_penalty, time_limit_s):
    """Solve the continuous-speed MILP from a graph plan and replay it exactly.

    Returns a Refinement whose rows came from the exact physics, or None when
    the MILP cannot run or does not beat the graph plan; ``info`` explains.
    """
    started = perf_counter()
    count = len(model.segments)
    info = {"name": "SCIP MILP", "intervals": count}
    if count > MAX_INTERVALS:
        info["detail"] = (
            f"Continuous refinement skipped: the route has more than "
            f"{MAX_INTERVALS} intervals."
        )
        return None, info
    vehicle, engine = model.vehicle, model.vehicle.engine
    gears = model.gear_count
    speeds_max = float(model.speeds[-1])
    u_max = speeds_max**2
    lengths = model.road["length"]
    density = model.road["density"]
    groups = np.round(density / AIR_REFERENCE, 2)
    fits = {
        (gear, group): fit_gear(model, gear, group * AIR_REFERENCE)
        for group in np.unique(groups)
        for gear in range(1, gears + 1)
    }
    idle_mg = model.road["idle_flow"] * 1e6

    # Graph plan: modes and speeds per interval, and frozen low-speed intervals.
    graph_gear = [row[4] for row in rows]
    graph_speed = [rows[0][1]] + [row[2] for row in rows]
    frozen = [min(row[1], row[2]) < FREEZE_SPEED for row in rows]

    def build(fix_modes, budget_s):
        """Build the model; with ``fix_modes`` the graph's modes are kept (an LP)."""
        solver = pywraplp.Solver.CreateSolver("SCIP")
        if solver is None:
            return None
        solver.SetTimeLimit(int(budget_s * 1000))
        infinity = solver.infinity()

        # Variables. Each interval has one mode: declutched, a fired gear, or (with
        # injection) a gear under fuel cut. Squared speeds and forces are
        # disaggregated per mode, so a mode's constraints scale with its binary
        # instead of big-M terms, which keeps the linear relaxation tight.
        u = [
            solver.NumVar(1.0001 if 0 < i < count else 0.0, u_max, f"u{i}")
            for i in range(count + 1)
        ]
        v = [solver.NumVar(0.0, speeds_max, f"v{i}") for i in range(count + 1)]
        z = [
            [solver.BoolVar(f"z{k}_{m}") for m in range(gears + 1)]
            for k in range(count)
        ]
        injected = model.engine.injected
        zc = [
            {
                g: solver.BoolVar(f"zc{k}_{g}")
                for g in range(1, gears + 1)
                if injected and fits[(g, groups[k])].motoring
            }
            for k in range(count)
        ]
        brake = [
            solver.NumVar(0.0, float(model.road["brake_capacity"][k]), f"B{k}")
            for k in range(count)
        ]
        time = [solver.NumVar(0.0, model.time_limit_s, f"t{k}") for k in range(count)]
        fuel = [solver.NumVar(0.0, infinity, f"f{k}") for k in range(count)]
        work = [solver.NumVar(0.0, infinity, f"W{k}") for k in range(count)]
        engage = [
            [solver.NumVar(0.0, 1.0, f"e{k}_{g}") for g in range(1, gears + 1)]
            for k in range(count)
        ]
        gear_shift = [
            [solver.NumVar(0.0, 1.0, f"s{k}_{g}") for g in range(1, gears + 1)]
            for k in range(count)
        ]
        cycle = [solver.NumVar(0.0, 1.0, f"d{k}") for k in range(count)]
        penalty = [solver.NumVar(0.0, infinity, f"p{k}") for k in range(count)]

        def engaged_in(k, g):
            return z[k][g] + zc[k][g] if g in zc[k] else z[k][g]

        # Speed from squared speed: chords of the concave square root keep v ≤ √u.
        root_knots = np.r_[0.0, np.geomspace(0.25, u_max, 28)]
        for i in range(count + 1):
            for b, c in chords(root_knots, np.sqrt(root_knots), root_knots):
                solver.Add(v[i] <= b * u[i] + c)
        start = model.settings.start_speed_mps
        solver.Add(u[0] == start**2)
        if model.settings.finish == "stop":
            solver.Add(u[count] == graph_speed[-1] ** 2)
        else:
            solver.Add(u[count] >= (model.finish_min + 1e-4) ** 2)

        # Travel time per interval from chords of 1/v, which never underestimate.
        v_floor = 0.5
        time_cuts = convex_chords(
            lambda x: 1 / x, np.geomspace(v_floor, speeds_max * 1.01, 40)
        )
        u_grid = np.linspace(1.0, u_max, 400)
        initial_gear = model.initial_gear
        mass = model.inertial_mass
        capacity_bound = float(np.max(model.road["brake_capacity"]))
        objective = solver.Objective()
        constant = 0.0
        shares = []  # Per interval: {mode key: (start u, end u)} for hints.

        for k in range(count):
            length = float(lengths[k])
            mean_u = 0.5 * (u[k] + u[k + 1])
            mean_v = 0.5 * (v[k] + v[k + 1])
            acceleration = (u[k + 1] - u[k]) * (1 / (2 * length))
            solver.Add(sum(z[k]) + sum(zc[k].values()) == 1)
            group = groups[k]
            if k == 0:
                previous_free = 0.0
                previous_gear = {
                    g: 1.0 if g == initial_gear else 0.0 for g in range(1, gears + 1)
                }
            else:
                previous_free = z[k - 1][0]
                previous_gear = {g: engaged_in(k - 1, g) for g in range(1, gears + 1)}
            if fix_modes or frozen[k]:
                mode = 0 if graph_gear[k] is None else graph_gear[k]
                solver.Add(z[k][mode] == 1)
            if frozen[k]:
                # Keep the graph's launch or stop: fixed mode, speeds, time and fuel.
                solver.Add(u[k] == rows[k][1] ** 2)
                solver.Add(u[k + 1] == rows[k][2] ** 2)
                solver.Add(time[k] == rows[k][5])
                solver.Add(fuel[k] == rows[k][6] * 1e6)
                solver.Add(work[k] == 0)
                replay = model.replay(*rows[k][:5])
                constant += replay[1] if replay else 0.0
                for g in range(gears):
                    solver.Add(engage[k][g] == 0)
                    solver.Add(gear_shift[k][g] == 0)
                solver.Add(cycle[k] == 0)
                shares.append({})
                continue

            # Clutch and gear transitions, like unit-commitment start-ups.
            for g in range(1, gears + 1):
                solver.Add(engage[k][g - 1] >= engaged_in(k, g) - previous_gear[g])
                solver.Add(gear_shift[k][g - 1] >= engage[k][g - 1] - previous_free)
                solver.Add(gear_shift[k][g - 1] <= engaged_in(k, g))
                for p in range(1, gears + 1):
                    if abs(g - p) >= 2:
                        solver.Add(engaged_in(k, g) + previous_gear[p] <= 1)
            solver.Add(cycle[k] >= previous_free - z[k][0])
            shift = sum(gear_shift[k])
            solver.Add(time[k] >= SHIFT_MIN_S * shift)
            solver.Add(brake[k] <= capacity_bound * (1 - cycle[k]))

            # Time, never underestimated.
            for b, c in time_cuts:
                solver.Add(time[k] >= length * (b * mean_v + c))

            # Disaggregated squared speeds per mode.
            modes = [("free", 0, z[k][0])]
            modes += [("fired", g, z[k][g]) for g in range(1, gears + 1)]
            modes += [("cut", g, binary) for g, binary in zc[k].items()]
            start_share, end_share = {}, {}
            for kind, g, binary in modes:
                key = (kind, g)
                start_share[key] = solver.NumVar(0.0, u_max, f"us{k}_{kind}{g}")
                end_share[key] = solver.NumVar(0.0, u_max, f"ue{k}_{kind}{g}")
                for share in (start_share[key], end_share[key]):
                    if g:
                        fit = fits[(g, group)]
                        solver.Add(share >= fit.u_low * binary)
                        solver.Add(share <= fit.u_high * binary)
                    else:
                        solver.Add(share <= u_max * binary)
                if kind == "cut":
                    fit = fits[(g, group)]
                    solver.Add(
                        start_share[key] + end_share[key] >= 2 * fit.u_cut * binary
                    )
            solver.Add(u[k] == sum(start_share.values()))
            solver.Add(u[k + 1] == sum(end_share.values()))
            shares.append(
                start_share
                | {("end",) + key: share for key, share in end_share.items()}
            )

            # Road loads. Drag uses the mean of squared speeds, which is at least
            # the squared mean speed, so it never understates resistance. Wind is
            # linearized about the graph speed, conservatively for its sign.
            drag = float(model.road["drag"][k])
            wind = float(model.road["headwind"][k])
            reference = max(1.0, 0.5 * (graph_speed[k] ** 2 + graph_speed[k + 1] ** 2))
            if wind >= 0:
                # Tangent of √u lies above √u.
                mean_speed = np.sqrt(reference) + (mean_u - reference) / (
                    2 * np.sqrt(reference)
                )
            else:
                # Chord of √u across half to double the reference lies below √u.
                low, high = reference / 2, reference * 2
                slope = (np.sqrt(high) - np.sqrt(low)) / (high - low)
                mean_speed = np.sqrt(low) + slope * (mean_u - low)
            aero = drag * (mean_u + 2 * wind * mean_speed + wind**2)
            resist = float(model.road["resist"][k])

            # Drive lost while the clutch re-engages, from the graph speed: the
            # delay's share of the interval times the full-load force there.
            quick = 1.2 * max(graph_speed[k], graph_speed[k + 1], 1.0)
            interval_s = length / quick
            idle = float(idle_mg[k])
            forces, crank_terms, fired_fuel = [], [], []
            for kind, g, binary in modes:
                if not g:
                    continue
                key = (kind, g)
                fit = fits[(g, group)]
                mode_u = 0.5 * (start_share[key] + end_share[key])
                force = solver.NumVar(-infinity, infinity, f"F{k}_{kind}{g}")
                solver.Add(force <= fit.peak * binary)
                solver.Add(force >= 1.5 * fit.floor * binary)
                ratio = float(model.wheel_torque_ratios[g - 1])
                inertia = model.crank_inertia * ratio**2 * vehicle.drivetrain.efficiency
                crank_terms.append(
                    inertia * (end_share[key] - start_share[key]) * (1 / (2 * length))
                )
                forces.append(force)
                if kind == "cut":
                    for b, c in fit.motoring:
                        solver.Add(force <= b * mode_u + c * binary)
                    continue
                target = quick * float(model.rpm_factors[g - 1]) * RPM_TO_RAD_S
                sync = 0.28 + min(
                    0.45,
                    model.crank_inertia
                    * abs(target - engine.idle_rpm * RPM_TO_RAD_S)
                    / model.clutch_torque_limit,
                )
                full = fit.peak  # Peak force bounds the loss at any speed.
                lost = min(1.0, sync / interval_s) * full
                shift_lost = (
                    min(1.0, (sync + vehicle.drivetrain.shift_time_s) / interval_s)
                    * full
                    - lost
                )
                for b, c in fit.upper:
                    solver.Add(
                        force
                        <= b * mode_u
                        + c * binary
                        - lost * engage[k][g - 1]
                        - shift_lost * gear_shift[k][g - 1]
                    )
                mode_fuel = solver.NumVar(0.0, infinity, f"fuel{k}_{g}")
                for a, b, c in fit.fuel:
                    solver.Add(
                        mode_fuel >= length * (a * force + b * mode_u + c * binary)
                    )
                fired_fuel.append(mode_fuel)
                # Work to spin the crank to gearbox speed when engaging this gear.
                omega = float(model.rpm_factors[g - 1]) * RPM_TO_RAD_S
                idle_omega = engine.idle_rpm * RPM_TO_RAD_S
                solver.Add(
                    work[k]
                    >= model.crank_inertia * omega**2 * u[k]
                    - model.crank_inertia * omega * idle_omega * v[k]
                    - model.crank_inertia * omega**2 * u_max * (1 - engage[k][g - 1])
                )
            crank = sum(crank_terms)
            drive = sum(forces)
            solver.Add(
                mass * acceleration + resist + aero + crank + work[k] * (1 / length)
                == drive - brake[k]
            )
            solver.Add(
                drive - crank
                <= float(model.road["normal"][k]) * vehicle.chassis.grip_coefficient
            )
            solver.Add(
                fuel[k] >= sum(fired_fuel) + idle * SYNC_DELAY_S * sum(engage[k])
            )
            # Idle charge: declutched, and with a carburetor also at closed throttle.
            longest = length / 1.0
            solver.Add(fuel[k] >= idle * time[k] - idle * longest * sum(zc[k].values()))

            # Speed-band penalty, from the lower convex hull versus squared speed.
            band = model.segments[k][3]
            if band:
                for b, c in band_penalty(model, length, band, u_grid):
                    solver.Add(penalty[k] >= b * mean_u + c)

            objective.SetCoefficient(
                fuel[k], model.fuel_weight * 1e-6 / model.fuel_scale
            )
            objective.SetCoefficient(time[k], model.time_weight / model.time_scale)
            objective.SetCoefficient(penalty[k], 1 / model.time_scale)
            for g in range(gears):
                objective.SetCoefficient(gear_shift[k][g], 0.25 / model.time_scale)
            objective.SetCoefficient(cycle[k], model.clutch_penalty / model.fuel_scale)

        elapsed = sum(time)
        solver.Add(elapsed <= model.time_limit_s)
        solver.Add(sum(fuel) <= model.initial_fuel * 1e6)
        if time_penalty is not None:
            lateness = solver.NumVar(0.0, infinity, "lateness")
            objective.SetCoefficient(lateness, 1)
            for slope, offset in zip(*time_penalty, strict=True):
                solver.Add(lateness >= slope * elapsed + offset)
        objective.SetOffset(constant)
        objective.SetMinimization()

        # Start from the graph plan.
        hints, values = [], []
        for k in range(count):
            mode = 0 if graph_gear[k] is None else graph_gear[k]
            for m in range(gears + 1):
                hints.append(z[k][m])
                values.append(1.0 if m == mode else 0.0)
        for i in range(count + 1):
            hints += [u[i], v[i]]
            values += [graph_speed[i] ** 2, graph_speed[i] * 0.999]
        for k, share in enumerate(shares):
            if not share:
                continue
            mode = ("free", 0) if graph_gear[k] is None else ("fired", graph_gear[k])
            for key, variable in share.items():
                hints.append(variable)
                if key == mode:
                    values.append(graph_speed[k] ** 2)
                elif key == ("end",) + mode:
                    values.append(graph_speed[k + 1] ** 2)
                else:
                    values.append(0.0)
        solver.SetHint(hints, values)
        return {
            "solver": solver,
            "z": z,
            "zc": zc,
            "u": u,
            "objective": objective,
            "hints": (hints, values),
        }

    initial_gear = model.initial_gear

    def replay(handles):
        """Exact physics of a solved model; returns (rows, cost) or a reason."""
        z, zc, u = handles["z"], handles["zc"], handles["u"]
        plan, total, gear_before = [], 0.0, initial_gear
        for k in range(count):
            mode = int(np.argmax([z[k][m].solution_value() for m in range(gears + 1)]))
            for g, binary in zc[k].items():
                if binary.solution_value() > 0.5:
                    mode = g
            gear = None if mode == 0 else mode
            start_speed = plan[-1][2] if plan else model.settings.start_speed_mps
            end_speed = float(np.sqrt(max(u[k + 1].solution_value(), 0.0)))
            if k + 1 == count and model.settings.finish == "stop":
                end_speed = graph_speed[-1]
            result = model.replay(k, start_speed, end_speed, gear_before, gear)
            if result is None:
                return f"failed the exact physics check at {model.stations[k]:.0f} m"
            plan.append(result[0])
            total += result[1]
            gear_before = gear
        seconds = sum(row[5] for row in plan)
        if seconds > model.time_limit_s + 1e-6:
            return "exceeded the time limit in exact replay"
        if sum(row[6] for row in plan) > model.initial_fuel:
            return "exceeded the fuel in the tank"
        if time_penalty is not None:
            slopes, offsets = time_penalty
            total += float(np.max(slopes * seconds + offsets))
        return plan, total

    candidates, notes = [], []
    # Phase 1: continuous speeds for the graph's gear and clutch sequence. With
    # the modes fixed this is a linear program, solved to proven optimality.
    lp = build(True, time_limit_s)
    if lp is None:
        info["detail"] = "The OR-Tools package did not provide SCIP."
        return None, info
    status = lp["solver"].Solve()
    info["lp_s"] = round(perf_counter() - started, 2)
    lp_values = None
    if status in (pywraplp.Solver.OPTIMAL, pywraplp.Solver.FEASIBLE):
        info["lp_status"] = (
            "optimal" if status == pywraplp.Solver.OPTIMAL else "feasible"
        )
        lp_values = {
            var.name(): var.solution_value() for var in lp["solver"].variables()
        }
        outcome = replay(lp)
        if isinstance(outcome, str):
            notes.append(f"The fixed-sequence plan {outcome}.")
        else:
            candidates.append(("fixed gear sequence", *outcome))
    else:
        notes.append("The fixed-sequence program found no plan.")

    # Phase 2: the full MILP may change gears and clutch, starting from phase 1.
    remaining = time_limit_s - (perf_counter() - started)
    if remaining >= 1:
        milp = build(False, remaining)
        solver, objective = milp["solver"], milp["objective"]
        if lp_values is not None:
            variables = solver.variables()
            solver.SetHint(
                variables, [lp_values.get(var.name(), 0.0) for var in variables]
            )
        status = solver.Solve()
        info["milp_s"] = round(perf_counter() - started, 2)
        if status in (pywraplp.Solver.OPTIMAL, pywraplp.Solver.FEASIBLE):
            info["milp_status"] = (
                "optimal" if status == pywraplp.Solver.OPTIMAL else "feasible"
            )
            info["milp_objective"] = objective.Value()
            info["milp_bound"] = objective.BestBound()
            if objective.Value() > 0:
                info["milp_gap"] = max(
                    0.0, 1 - objective.BestBound() / objective.Value()
                )
            outcome = replay(milp)
            if isinstance(outcome, str):
                notes.append(f"The free-sequence plan {outcome}.")
            else:
                candidates.append(("free gear sequence", *outcome))
        else:
            notes.append("The free-sequence MILP found no plan in its time limit.")
    info["solve_s"] = round(perf_counter() - started, 2)
    info["graph_objective"] = graph_cost
    if notes:
        info["notes"] = notes
    if not candidates:
        info["detail"] = " ".join(notes) + " The graph plan was kept."
        return None, info
    phase, plan, total = min(candidates, key=lambda item: item[2])
    info["phase"] = phase
    info["replayed_objective"] = total
    if total >= graph_cost - 1e-9:
        info["detail"] = (
            "The continuous refinement did not improve on the graph plan "
            "after the exact physics check."
        )
        return None, info
    info["status"] = (
        info.get("milp_status", "feasible")
        if phase == "free gear sequence"
        else info.get("lp_status", "feasible")
    )
    return Refinement(plan, total, info), info
