"""Route-wide optimal control delegated to compiled graph and MIP solvers."""

from base64 import b64decode, b64encode
from collections.abc import Sequence
from dataclasses import asdict, dataclass, replace
from gzip import compress, decompress
from json import dumps, loads
from math import sqrt
from typing import Any

import numpy as np

from .cycle_policy import CyclePolicy
from .domain import (
    RPM_TO_RAD_S,
    Band,
    Route,
    RouteEvent,
    Settings,
    Vehicle,
)
from .mesh import grid_route
from .physics import (
    TorqueCurve,
    clamp,
    estimate_curve,
    road_loads,
)
from .progress import ProgressCallback, StageProgress
from .route_model import (
    EDGE_TYPES,
    STOP_SPEED,
    Corridor,
    Edges,
    GridTooLarge,
    PlanRow,
    Profile,
    RouteModel,
    Wait,
)
from .signal_policy import PolicyGraph, price_policy
from .solver_adapter import PathProblem, PathSolution, solve_path

MODEL_VERSION = "spatial-physics-v9"
OPTIMIZER_VERSION = "spatial-path-v20"
MAX_SPEED_STEP = 4.0  # m/s. Coarsest grid tried automatically for long routes.
# After the whole grid, passes with finer steps look only near the best plan.
FINEST_SPEED_STEP = 0.0625  # m/s
FINEST_LIGHT_STEP = 0.125  # m/s. Routes with lights gain little beyond this.
STEP_DIVISION = 4  # how much finer each pass may be than the one before
CORRIDOR_TRIPS = 200  # sampled trips that mark where to look on routes with lights
MIN_CORRIDOR = 0.75  # m/s
CORRIDOR_STEPS = 3  # steps of the previous grid kept on either side of its plan

# Seed, edge ids, stops (station, seconds, fuel, engine off), lights and score.
SampledTrip = tuple[int, np.ndarray, list, list, float]


@dataclass(slots=True)
class Tracking:
    below_s: float = 0.0
    above_s: float = 0.0
    max_below_mps: float = 0.0
    max_above_mps: float = 0.0
    below_integral: float = 0.0
    above_integral: float = 0.0
    tracking_integral: float = 0.0

    def add(self, band: Band, start_speed: float, end_speed: float, dt: float) -> None:
        minimum, average, maximum = band
        cuts = [0.0, 1.0]
        if start_speed != end_speed:
            cuts += sorted(
                (speed - start_speed) / (end_speed - start_speed)
                for speed in (minimum, maximum)
                if min(start_speed, end_speed) < speed < max(start_speed, end_speed)
            )
            cuts.sort()
        for a, b in zip(cuts, cuts[1:]):
            v0, v1 = (start_speed + x * (end_speed - start_speed) for x in (a, b))
            span = (b - a) * dt
            below = (max(0, minimum - v0), max(0, minimum - v1))
            above = (max(0, v0 - maximum), max(0, v1 - maximum))
            deviations = (
                (0.0, 0.0)
                if average is None
                else (
                    clamp(v0, minimum, maximum) - average,
                    clamp(v1, minimum, maximum) - average,
                )
            )
            for distances, integral in (
                (below, "below_integral"),
                (above, "above_integral"),
                (deviations, "tracking_integral"),
            ):
                left, right = (distance / 10 for distance in distances)
                setattr(
                    self,
                    integral,
                    getattr(self, integral)
                    + span * (left**2 + left * right + right**2) / 3,
                )
            if max(below) > 1e-9:
                self.below_s += span
            if max(above) > 1e-9:
                self.above_s += span
            self.max_below_mps = max(self.max_below_mps, *below)
            self.max_above_mps = max(self.max_above_mps, *above)


def _edge_row(
    edges: Edges,
    edge: int,
    index: int,
    v0: float,
    v1: float,
    previous_gear: int,
    gear: int,
) -> PlanRow:
    values = (
        float(getattr(edges, name)[edge])
        for name in ("time_s", "fuel_kg", "load", "brake_n", "drive_n")
    )
    return PlanRow(index, v0, v1, previous_gear, gear, *values)


def _path_rows(model: RouteModel, edges: Edges, path: np.ndarray) -> list[PlanRow]:
    """Per-interval rows of a solver path, expanding multi-interval glides."""
    size = model.layer_size
    rows, node = [], model.source
    coast_origin = None
    for edge in path[:-1]:
        tail, head = int(edges.tails[edge]), int(edges.heads[edge])
        start, signed_span = tail // size, int(edges.span[edge])
        span = abs(signed_span)
        if tail != node or head // size != start + span:
            raise RuntimeError("The solver returned a discontinuous route plan.")
        if span == 0:
            coast_origin = tail if head % size < model.launch_nodes else None
            node = head
            continue
        v0, previous_gear = model.decode(tail if coast_origin is None else coast_origin)
        coast_origin = None
        v1, engaged_gear = model.decode(head)
        if signed_span < 0:
            rows.extend(
                model.expand_shift(
                    start,
                    span,
                    v0,
                    v1,
                    previous_gear,
                    engaged_gear,
                )
            )
        elif span == 1:
            rows.append(
                _edge_row(edges, edge, start, v0, v1, previous_gear, engaged_gear)
            )
        elif 0 < engaged_gear != previous_gear > 0:
            rows.extend(
                model.expand_gear_shift(
                    start, span, v0, v1, previous_gear, engaged_gear
                )
            )
        else:
            rows.extend(
                model.expand_glide(
                    start,
                    span,
                    v0,
                    v1,
                    previous_gear,
                    engaged_gear,
                    pull=edges.load[edge] > 0,
                )
            )
        node = head
    if edges.tails[path[-1]] != node or edges.heads[path[-1]] != model.sink:
        raise RuntimeError("The solver route plan did not reach its terminal state.")
    return rows


def _plan_result(
    model: RouteModel, rows: list[PlanRow], signal_waits: dict[int, Wait] | None = None
) -> dict[str, Any]:
    """Serialize per-interval rows and derive the summaries from them.

    ``signal_waits`` holds the red lights this trip met, by station.
    """
    waits = {**model.waits, **(signal_waits or {})}
    vehicle, engine = model.vehicle, model.vehicle.engine
    time = fuel = slip_s = slip_j = 0.0
    acceleration_to_50 = None
    tracking = Tracking() if model.targets else None
    energy = dict.fromkeys(
        ("drive_j", "aero_j", "rolling_j", "grade_j", "brake_j"), 0.0
    )
    plan, telemetry, rpm_trace, shifts = [], [], [], []
    peak_speed = model.settings.start_speed_mps
    if [row.index for row in rows] != list(range(len(model.segments))):
        raise RuntimeError("The solver did not cover every route interval once.")
    for row in rows:
        index, v0, v1 = row.index, row.v0, row.v1
        previous_mode, mode, phase = row.previous_gear, row.gear, row.phase
        load, brake, drive = row.load, row.brake_n, row.drive_n
        wait = waits.get(index)
        wait_s, wait_fuel = (wait.seconds, wait.fuel_kg) if wait else (0.0, 0.0)
        engine_off_wait = wait is not None and wait.engine_off
        duration = row.time_s - wait_s
        left, right = model.stations[index : index + 2]
        shifting = phase is not None and phase.crank_rpm is not None
        # The clutch may close partway through a shift, or only as it ends.
        clutch = mode > 0 and (
            phase is None
            or phase.locks_at_s is not None
            and phase.locks_at_s < duration
        )
        gear = model.selected_gear(mode)
        previous_gear = model.selected_gear(previous_mode)
        clicks = abs(gear - previous_gear)
        click_time = (
            vehicle.drivetrain.shift_time_s
            if clutch
            else vehicle.drivetrain.click_time_s
        )
        if phase and phase.click_at_s is not None:
            click_time = phase.click_at_s
        if (clutch and clicks > 1) or clicks * click_time > duration:
            raise RuntimeError(
                "The selected route plan has an infeasible sequential gear change."
            )
        road = model.interval_road(left, right)
        length, mid_speed = right - left, (v0 + v1) / 2
        loads = road_loads(road, vehicle, mid_speed, model.mass)
        brake_fraction = brake / min(
            model.road["grip"][index],
            model.mass * vehicle.chassis.brake_limit_mps2,
        )
        factor = model.rpm_factors[gear - 1]
        rpm = max(engine.idle_rpm, mid_speed * factor) if clutch else engine.idle_rpm
        if shifting and not clutch:
            rpm = sum(phase.crank_rpm) / 2
        option = model.launch_option(previous_mode)
        launch_rpm = None if option is None else model.launch_rpms[option]
        launch = launch_rpm is not None
        delay = 0.0
        sync_time = phase.sync_s if phase else 0.0
        heat = phase.heat_j if phase else 0.0
        if launch and index == 0 and model.settings.start_speed_mps == 0:
            delay, _ = model.spin_up(launch_rpm, loads.density)
        if shifting and clutch:
            delay = phase.locks_at_s
        elif clutch and not launch and mode != previous_mode:
            delay, _, heat, sync_time = map(
                float,
                model.engagement(
                    gear, v0, previous_mode if previous_mode > 0 else None
                ),
            )
        lock_time = delay
        motion_time = duration - delay if launch else duration
        acceleration = (v1 - v0) / motion_time
        if launch:
            lock_speed = launch_rpm / factor
            lock_time = (
                delay + (lock_speed - v0) / acceleration
                if v1 >= lock_speed
                else float("inf")
            )
            launch_slip = max(0, min(duration, lock_time) - delay)
            launch_torque = drive / (
                model.wheel_torque_ratios[0] * vehicle.drivetrain.efficiency
            ) + model._drag(0.0)
            slip_start = v0 * factor
            slip_end = min(launch_rpm, v1 * factor)
            heat += (
                launch_torque
                * max(0, launch_rpm - (slip_start + slip_end) / 2)
                * RPM_TO_RAD_S
                * launch_slip
            )
            rpm = max(rpm, launch_rpm)
        else:
            launch_slip = 0.0
        slip_duration = min(duration, sync_time + launch_slip)
        slip_s += slip_duration
        slip_j += heat

        def position(offset: float) -> float:
            if offset == duration:
                return right
            if launch:
                offset = max(0, offset - delay)
            return left + v0 * offset + 0.5 * acceleration * offset**2

        direction = 1 if gear > previous_gear else -1
        for click, next_gear in enumerate(
            range(previous_gear + direction, gear + direction, direction), 1
        ):
            shift_time = click * click_time
            shifts.append(
                {
                    "distance_m": position(min(duration, shift_time)),
                    "time_s": time + wait_s + shift_time,
                    "gear": next_gear,
                }
            )

        def interval_rpm(offset: float) -> float:
            if not clutch:
                return phase.crank_rpm[1] if shifting else engine.idle_rpm
            floor = launch_rpm if launch else engine.idle_rpm
            if launch:
                offset = max(0, offset - delay)
            return max(floor, (v0 + acceleration * offset) * factor)

        rpm_points = []
        if wait_s:
            wait_rpm = 0.0 if engine_off_wait else engine.idle_rpm
            rpm_trace.extend(
                [
                    {
                        "distance_m": left,
                        "time_s": time,
                        "rpm": wait_rpm,
                        "clutch": False,
                        "speed_mps": 0.0,
                    },
                    {
                        "distance_m": left,
                        "time_s": time + wait_s,
                        "rpm": wait_rpm,
                        "clutch": False,
                        "speed_mps": 0.0,
                    },
                ]
            )
        if shifting:
            rpm_points.append((0.0, phase.crank_rpm[0], False))
        elif delay:
            free_start = (
                max(engine.idle_rpm, v0 * model.rpm_factors[previous_mode - 1])
                if previous_mode > 0 and not launch
                else engine.idle_rpm
            )
            rpm_points.append((0.0, free_start, False))
        if clutch or not shifting:
            rpm_points.append(
                (delay, interval_rpm(delay), clutch and delay >= lock_time)
            )
        if delay < lock_time < duration:
            rpm_points.append((lock_time, interval_rpm(lock_time), True))
        rpm_points.append(
            (duration, interval_rpm(duration), clutch and duration >= lock_time)
        )
        if phase and phase.locks_at_s == duration:
            rpm_points.append((duration, v1 * factor, True))
        for offset, point_rpm, locked in rpm_points:
            moving = max(0, offset - delay) if launch else offset
            rpm_trace.append(
                {
                    "distance_m": position(offset),
                    "time_s": time + wait_s + offset,
                    "rpm": point_rpm,
                    "clutch": locked,
                    "speed_mps": v0 + acceleration * moving,
                }
            )
        if acceleration_to_50 is None and v0 < 50 / 3.6 <= v1:
            acceleration_to_50 = (
                time
                + wait_s
                + (delay if launch else 0)
                + (50 / 3.6 - v0) / acceleration
            )
        peak_speed = max(peak_speed, v1)
        if tracking and road.band:
            tracking.add(road.band, v0, v1, motion_time)
            if launch and delay:
                tracking.add(road.band, v0, v0, delay)
        aero, rolling, grade = (
            force * length for force in (loads.aero_n, loads.rolling_n, loads.grade_n)
        )
        energy["aero_j"] += aero
        energy["rolling_j"] += rolling
        energy["grade_j"] += grade
        energy["brake_j"] += brake * length
        energy["drive_j"] += drive * length
        controls = {
            "gear": gear,
            "clutch": clutch,
            "shifting": shifting and not clutch,
            "rpm": rpm,
            "load": load,
            "brake": brake_fraction,
            "fuel_kg_s": max(0.0, row.fuel_kg - wait_fuel) / max(duration, 1e-9),
        }
        grip = model.road["grip"][index]
        lateral, lateral_fraction = model.corner_load(
            v0, v1, road.curvature_per_m, grip
        )
        controls.update(
            wet_road=model.wet_road[index],
            effective_grip_coefficient=vehicle.chassis.grip_coefficient
            * model.road["grip_scale"][index],
            lateral_accel_mps2=lateral,
            lateral_grip_fraction=lateral_fraction,
            combined_grip_fraction=float(
                np.hypot(
                    lateral_fraction,
                    (drive - brake) / grip,
                )
            ),
        )
        if wait_s:
            idle_rpm = 0.0 if engine_off_wait else engine.idle_rpm
            telemetry.append(
                {
                    "distance_m": left,
                    "time_s": time,
                    "speed_mps": 0.0,
                    "fuel_kg": fuel,
                    "gear": gear,
                    "clutch": False,
                    "shifting": False,
                    "rpm": idle_rpm,
                    "load": 0.0,
                    "brake": 0.0,
                    "lateral_accel_mps2": 0.0,
                    "lateral_grip_fraction": 0.0,
                    "combined_grip_fraction": 0.0,
                    "fuel_kg_s": 0.0 if engine_off_wait else wait_fuel / wait_s,
                }
            )
        telemetry.append(
            {
                "distance_m": left,
                "time_s": time + wait_s,
                "speed_mps": v0,
                "fuel_kg": fuel + wait_fuel,
                **controls,
                "rpm": rpm_points[0][1],
            }
        )
        plan.append(
            {
                "start_distance_m": left,
                "end_distance_m": right,
                "start_time_s": time,
                "start_speed_mps": v0,
                "end_speed_mps": v1,
                "duration_s": row.time_s,
                "motion_duration_s": duration,
                "event_wait_s": wait_s,
                "engine_off_wait": engine_off_wait,
                "fuel_kg": row.fuel_kg,
                "brake_force_n": brake,
                "drive_force_n": drive,
                "clutch_slip_s": slip_duration,
                "clutch_slip_j": heat,
                "launch_rpm": launch_rpm,
                **controls,
            }
        )
        time += row.time_s
        fuel += row.fuel_kg
    finish_speed = rows[-1].v1
    telemetry[0]["gear"] = model.initial_gear
    telemetry.append(
        {
            **telemetry[-1],
            "distance_m": model.route.length,
            "time_s": time,
            "speed_mps": finish_speed,
            "fuel_kg": fuel,
            "rpm": rpm_trace[-1]["rpm"],
        }
    )
    kinetic_delta = (
        0.5
        * model.inertial_mass
        * (finish_speed**2 - model.settings.start_speed_mps**2)
    )
    waited_s = sum(wait.seconds for wait in waits.values())
    residual = energy["drive_j"] - kinetic_delta
    residual -= sum(value for key, value in energy.items() if key != "drive_j")
    if abs(residual) > 1e-7 * max(1, *map(abs, energy.values())):
        raise RuntimeError("The selected route plan violates its energy balance.")
    result = {
        "feasible": True,
        "reason": None,
        "plan": plan,
        "telemetry": telemetry,
        "rpm_trace": rpm_trace,
        "shifts": shifts,
        "summary": {
            "distance_m": model.route.length,
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / vehicle.fuel.density_kg_l,
            "max_speed_mps": peak_speed,
            "finish_speed_mps": finish_speed,
            "finish_kinetic_j": 0.5 * model.inertial_mass * finish_speed**2,
            "kinetic_delta_j": kinetic_delta,
            "acceleration_to_50_kph_s": acceleration_to_50,
            "clutch_slip_s": slip_s,
            "clutch_slip_j": slip_j,
            "event_wait_s": waited_s,
            "engine_off_wait_s": sum(
                wait.seconds for wait in waits.values() if wait.engine_off
            ),
            "event_stops": len(waits),
            "start_stop_restarts": sum(wait.engine_off for wait in waits.values()),
            "restart_fuel_l": sum(
                wait.fuel_kg for wait in waits.values() if wait.engine_off
            )
            / vehicle.fuel.density_kg_l,
            "launch_rpm": plan[0]["launch_rpm"],
            "declutched_time_s": sum(
                step["event_wait_s"]
                + (
                    0
                    if step["clutch"] or step["shifting"]
                    else step["motion_duration_s"]
                )
                for step in plan
            ),
            "clutch_engagements": sum(
                not left["clutch"] and not left["shifting"] and right["clutch"]
                for left, right in zip(plan, plan[1:])
            ),
            "energy_j": energy,
            "energy_residual_j": residual,
        },
    }
    if tracking:
        result["speed_tracking"] = {
            **asdict(tracking),
            "reference_rmse_mps": 10
            * sqrt(tracking.tracking_integral / max(1e-9, time - waited_s)),
        }
    if model.goal is not None:
        result["goal"] = {"target_s": model.goal, "difference_s": time - model.goal}
    return result


def build_graph(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent] = (),
    progress: ProgressCallback | None = None,
) -> tuple[RouteModel, Edges | None, dict[str, Any], float | None]:
    # Long routes coarsen the speed grid until the graph fits in memory.
    step, coarsened_to = settings.speed_step_mps, None
    grid_scale = 1.0
    while True:
        grid_settings = settings.model_copy(update={"speed_step_mps": step})
        model = RouteModel(route, vehicle, grid_settings, curve, grid_scale, signals)
        try:
            edges = model.build(progress)
            break
        except GridTooLarge:
            if model.interval_budget > model.minimum_intervals:
                grid_scale *= 0.65
                continue
            if step >= MAX_SPEED_STEP:
                raise
            step = min(MAX_SPEED_STEP, step * 2)
            coarsened_to = step
            grid_scale = 1.0
    metadata = {
        "step_min_m": settings.step_min_m,
        "step_max_m": settings.step_max_m,
        "interval_budget": model.interval_budget,
        "control_intervals": len(model.stations) - 1,
        "speed_step_mps": step,
    }
    return model, edges, metadata, coarsened_to


def _best_path(
    model: RouteModel,
    edges: Edges,
    progress: ProgressCallback | None = None,
    exact=True,
) -> PathSolution:
    return solve_path(
        PathProblem(
            model.source,
            model.sink,
            edges.tails,
            edges.heads,
            edges.costs,
            edges.time_s,
            edges.fuel_kg,
            model.time_limit_s,
            model.initial_fuel,
            model.time_penalty(),
            edges.tails // model.layer_size,
        ),
        progress=progress,
        exact=exact,
    )


def _build_near(
    model: RouteModel,
    route: Route,
    signals: Sequence[RouteEvent],
    step: float,
    margin: float,
    plans: Sequence[Profile],
) -> tuple[RouteModel, Edges] | None:
    """The graph of a finer speed grid near some plans, if it fits and connects."""
    settings = model.settings.model_copy(update={"speed_step_mps": step})
    while margin >= 2 * step:
        near = RouteModel(
            route,
            model.vehicle,
            settings,
            model.curve,
            signals=signals,
            corridor=Corridor(plans, margin),
        )
        try:
            edges = near.build()
        except GridTooLarge:
            margin /= 2
            continue
        return None if edges is None else (near, edges)
    return None


def _finer_steps(step: float, finest: float) -> list[tuple[float, float]]:
    """The speed step and corridor margin of each pass after a grid."""
    passes = []
    while step > finest:
        finer = max(finest, step / STEP_DIVISION)
        passes.append((finer, max(MIN_CORRIDOR, CORRIDOR_STEPS * step)))
        step = finer
    return passes


def _solve_single(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    model, edges, metadata, coarsened_to = build_graph(
        route, vehicle, settings, curve, progress=progress
    )
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**metadata, "name": "Route model", "status": "infeasible"},
        }
    path_stage = StageProgress(progress, "path", 1)
    path_stage.advance(0)
    solution = _best_path(model, edges, progress)
    path_stage.finish()
    solver = {
        **metadata,
        "name": solution.method,
        "status": solution.status,
        "transitions": len(edges.tails),
    }
    if solution.detail is not None:
        solver["detail"] = solution.detail
    if solution.status == "infeasible":
        return {
            "feasible": False,
            "reason": "No route plan meets the vehicle, terminal and resource constraints on the solver grid.",
            "solver": solver,
        }
    if solution.path is None:
        raise RuntimeError(
            solution.detail
            or "The coupled solver stopped before finding a feasible plan."
        )
    solver.update(objective=solution.objective, best_bound=solution.best_bound)
    rows = _path_rows(model, edges, solution.path)
    passes = _finer_steps(metadata["speed_step_mps"], FINEST_SPEED_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        plan = np.array([rows[0].v0, *(row.v1 for row in rows)])
        near = _build_near(
            model, route, (), step, margin, [(np.array(model.stations), plan)]
        )
        if near is None:
            continue
        finer = _best_path(*near, exact=False)
        if finer.path is None or finer.objective >= solver["objective"]:
            continue
        model, edges = near
        rows = _path_rows(model, edges, finer.path)
        solver.update(
            status="feasible",
            objective=finer.objective,
            best_bound=None,
            grid_objective=solution.objective,
            control_intervals=len(model.stations) - 1,
            finest_speed_step_mps=step,
        )
    finer_stage.finish()
    if coarsened_to is not None:
        note = (
            f"The route needed a coarser {coarsened_to:g} m/s speed grid to fit in "
            "memory."
        )
        solver["detail"] = " ".join(filter(None, [note, solver.get("detail")]))
    result = _plan_result(model, rows)
    summary = result["summary"]
    if (
        summary["fuel_kg"] > model.initial_fuel + 1e-8
        or summary["travel_time_s"] > model.time_limit_s + 1e-7
    ):
        raise RuntimeError("The selected route plan violates its time or fuel limit.")
    return {**result, "solver": solver}


def signal_events(route: Route) -> list[RouteEvent]:
    candidates = sorted(
        (event for event in route.events if event.is_uncertain),
        key=lambda event: event.distance_m,
    )
    signals = []
    for light in candidates:
        if not signals or light.distance_m - signals[-1].distance_m > 30:
            signals.append(light)
    kept = {id(light) for light in signals}
    for light in candidates:
        if id(light) not in kept and light.wave is not None:
            raise ValueError(
                f"The light at {light.distance_m:g} m in wave {light.wave} is "
                "within 30 m of another light; move it or take it out of the wave"
            )
    return signals


def solve(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    *,
    curve: TorqueCurve | None = None,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    """Plan a route. Its events move to the checkpoint grid first."""
    route = grid_route(route, settings.step_min_m)
    curve = curve or estimate_curve(vehicle.engine)
    signals = signal_events(route)
    if not signals:
        return _solve_single(route, vehicle, settings, curve, progress)
    return _solve_signals(route, vehicle, settings, curve, signals, progress)


def _expected_goal(model: RouteModel, time: float) -> dict[str, Any]:
    """Expected arrival against the target; empty when no target is set."""
    if model.goal is None:
        return {}
    return {"goal": {"target_s": model.goal, "difference_s": time - model.goal}}


def _light_policy(model: RouteModel, edges: Edges) -> CyclePolicy:
    settings = model.settings
    stopped = (
        model.speeds[np.arange(model.layer_size) % model.speed_count] == STOP_SPEED
    )

    def open_launch(tail: np.ndarray, head: np.ndarray) -> np.ndarray:
        # At an open light the rider can also creep through in first gear.
        in_first = tail // model.speed_count % model.gear_count == 0
        return (head < model.launch_nodes) | in_first

    return CyclePolicy(
        PolicyGraph(
            edges, model.layer_size, model.source, model.sink, stopped, open_launch
        ),
        model.stations,
        model.speeds[np.arange(model.layer_size) % model.speed_count],
        model.timed_signals,
        settings.stop_deceleration_mps2,
        settings.signal_bucket_s,
    )


def _trip_profiles(
    model: RouteModel, edges: Edges, policy: CyclePolicy, decisions: list
) -> list[Profile]:
    """Speeds of sampled trips through the lights."""
    seed = model.settings.signal_seed
    stations = np.array(model.stations)
    profiles = {}
    for i in range(CORRIDOR_TRIPS):
        path, _, _ = policy.follow(decisions, np.random.default_rng(seed + i))
        if path.tobytes() not in profiles:
            layers, local = np.divmod(edges.tails[path], model.layer_size)
            profiles[path.tobytes()] = (
                stations[layers],
                model.speeds[local % model.speed_count],
            )
    return list(profiles.values())


def _solve_signals(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent],
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    model, edges, metadata, coarsened = build_graph(
        route, vehicle, settings, curve, signals, progress=progress
    )
    solver = {
        **metadata,
        "name": "Backward signal cycle policy",
        "detail": (
            "Signal states can affect controls at the first station within visibility. "
            "Pooled-label search and SCIP are skipped."
        ),
    }
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**solver, "status": "infeasible"},
        }
    if coarsened:
        solver["detail"] += f" The speed grid was coarsened to {coarsened:g} m/s."
    for name, count, speed in model.wave_summaries:
        solver["detail"] += (
            f" Wave {name} syncs {count} lights at {speed * 3.6:.1f} km/h."
        )
    policy = _light_policy(model, edges)
    fallback = [
        f"{model.stations[light.base.station]:g} m"
        for light in model.timed_signals
        if not light.cycle
    ]
    if fallback:
        solver["detail"] += (
            " Binary fallback at "
            + ", ".join(fallback)
            + " to bound the joint clock state count."
        )
    selected, diagnostic = price_policy(
        policy,
        model.time_limit_s,
        model.initial_fuel,
        model.goal,
        progress=progress,
    )
    if selected is None:
        if diagnostic is None:
            reveal = policy.dead_reveal
            distance = model.stations[reveal]
            reason = (
                f"No shared policy can reach all possible signal outcomes at "
                f"the {distance:.2f} m visibility station. Check nearby stops, "
                f"visibility, and the braking and speed grid limits. "
                f"{model.describe_gap(max(0, reveal - 1))}"
            )
        else:
            elapsed, _, worst_fuel = diagnostic
            reason = (
                f"No priced policy meets the resource limits. The last candidate "
                f"takes {elapsed:.1f} s on average (safety bound {model.time_limit_s:.1f} s) "
                f"and uses up to {worst_fuel / vehicle.fuel.density_kg_l:.3f} L."
            )
        return {
            "feasible": False,
            "reason": reason,
            "solver": {**solver, "status": "infeasible"},
        }

    passes = _finer_steps(metadata["speed_step_mps"], FINEST_LIGHT_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        trips = _trip_profiles(model, edges, policy, selected[3])
        near = _build_near(model, route, signals, step, margin, trips)
        if near is None:
            continue
        finer_policy = _light_policy(*near)
        finer, _ = price_policy(
            finer_policy,
            near[0].time_limit_s,
            near[0].initial_fuel,
            near[0].goal,
            prices=selected[4:],
        )
        if finer is None or finer[0] >= selected[0]:
            continue
        solver.setdefault("grid_objective", selected[0])
        solver.update(
            control_intervals=len(near[0].stations) - 1, finest_speed_step_mps=step
        )
        (model, edges), policy, selected = near, finer_policy, finer
    finer_stage.finish()
    score, time, fuel, decisions, time_price, fuel_price = selected
    priced = bool(time_price or fuel_price or (model.goal and time > model.goal))
    solver.update(
        status="feasible" if priced or "grid_objective" in solver else "optimal",
        transitions=len(edges.tails),
    )
    if priced:
        solver["detail"] += (
            " The arrival target, safety time bound and fuel limit use priced policy candidates."
        )
    return _cycle_result(
        model, edges, policy, decisions, solver, score, time, fuel, progress
    )


def _cycle_result(
    model: RouteModel,
    edges: Edges,
    policy: CyclePolicy,
    decisions: list,
    solver: dict[str, Any],
    score: float,
    time: float,
    fuel: float,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    settings = model.settings
    density = model.vehicle.fuel.density_kg_l
    totals = np.empty((settings.signal_draws, 3))
    saved, opened, worst = [], None, None
    worst_score = -float("inf")
    draws = StageProgress(progress, "draws", settings.signal_draws)
    for i in range(settings.signal_draws):
        draws.advance(i)
        seed = (settings.signal_seed + i) % 2**32
        path, waits, signals = policy.follow(decisions, np.random.default_rng(seed))
        wait_time = sum(row[1] for row in waits)
        wait_fuel = sum(row[2] for row in waits)
        base_score = (
            edges.costs[path].sum()
            + model.time_weight * wait_time / model.time_scale
            + model.fuel_weight * wait_fuel / model.fuel_scale
        )
        totals[i] = (
            edges.time_s[path].sum() + wait_time,
            (edges.fuel_kg[path].sum() + wait_fuel) / density,
            base_score,
        )
        sample = (seed, path, waits, signals, base_score)
        saved.append(sample)
        if opened is None and all(
            signal["arrival_colour"] == "green" for signal in signals
        ):
            opened = sample
        if base_score > worst_score:
            worst, worst_score = sample, base_score
        draws.advance(i + 1)
    draws.finish()

    if opened is None:
        seed = (settings.signal_seed + settings.signal_draws) % 2**32
        green_trip = policy.follow(
            decisions, np.random.default_rng(seed), green_only=True
        )
        if green_trip is not None:
            path, waits, timeline = green_trip
            opened = (seed, path, waits, timeline, float(edges.costs[path].sum()))
    first = _render_cycle_trace(model, edges, saved[0], solver)
    return {
        **first,
        "solver": {**solver, "objective": score},
        "expected": {
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / density,
            "score": score,
            "evaluation": "The backward pass averages the observed signal cycles. The spread comes from seeded policy replays.",
            **_expected_goal(model, time),
        },
        "signal_replay": _pack_cycle_draws(model, edges, saved),
        "signal_spread": signal_spread(totals),
        "scenarios": {
            "sampled": first,
            "all_green": _render_cycle_trace(model, edges, opened, solver),
            "worst": _render_cycle_trace(model, edges, worst, solver),
        },
    }


def _render_cycle_trace(
    model: RouteModel, edges: Edges, sample: SampledTrip | None, solver: dict[str, Any]
) -> dict[str, Any]:
    if sample is None:
        return {
            "feasible": False,
            "reason": "The sampled policy replays did not find a trip that reached every light on green.",
        }
    seed, path, waits, signals, value = sample
    rows, signal_waits = _path_rows(model, edges, path), {}
    for station, *wait in waits:
        wait = signal_waits[station] = Wait(*wait)
        row = rows[station]
        rows[station] = replace(
            row, time_s=row.time_s + wait.seconds, fuel_kg=row.fuel_kg + wait.fuel_kg
        )
    return {
        **_plan_result(model, rows, signal_waits),
        "solver": {**solver, "objective": value},
        "signal_seed": seed,
        "signal_timeline": signals,
    }


def _pack_cycle_draws(
    model: RouteModel, edges: Edges, samples: list[SampledTrip]
) -> str:
    """Persist only the graph edges used by the replay bank."""
    used = np.unique(np.concatenate([sample[1] for sample in samples]))
    payload = {
        "speed_step_mps": model.settings.speed_step_mps,
        "grid_scale": model.grid_scale,
        "corridor": model.corridor
        and {
            "plans": [
                [axis.tolist() for axis in plan] for plan in model.corridor.plans
            ],
            "margin": model.corridor.margin,
        },
        "edges": [getattr(edges, field)[used].tolist() for field in EDGE_TYPES],
        "samples": [
            (
                seed,
                b64encode(np.searchsorted(used, path).astype("<i4").tobytes()).decode(
                    "ascii"
                ),
                waits,
                timeline,
                score,
            )
            for seed, path, waits, timeline, score in samples
        ],
    }
    return b64encode(
        compress(
            dumps(payload, separators=(",", ":"), allow_nan=False).encode(),
            compresslevel=3,
        )
    ).decode("ascii")


def signal_spread(totals: np.ndarray) -> dict[str, Any]:
    p10, p90 = np.quantile(totals, [0.1, 0.9], axis=0)
    fields = ("travel_time_s", "fuel_l", "score")
    return {
        "draws": len(totals),
        "mean": dict(zip(fields, totals.mean(axis=0), strict=True)),
        "p10": dict(zip(fields, p10, strict=True)),
        "p90": dict(zip(fields, p90, strict=True)),
    }


def replay_cycle_draw(
    result: dict[str, Any],
    index: int,
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    *,
    draws: int | None = None,
) -> dict[str, Any]:
    archive = result.get("signal_replay")
    if not archive:
        raise ValueError("This result has no sampled signal trips.")
    payload = loads(decompress(b64decode(archive)))
    samples = payload["samples"]
    if not 0 <= index < len(samples):
        raise ValueError("The sampled trip index is outside this run.")
    if draws is not None and not 1 <= draws <= len(samples):
        raise ValueError("The requested draw count exceeds the saved sampling bank.")
    corridor = payload["corridor"]
    if corridor is not None:
        plans = [tuple(map(np.array, plan)) for plan in corridor["plans"]]
        corridor = Corridor(plans, corridor["margin"])
    model = RouteModel(
        route,
        vehicle,
        settings.model_copy(update={"speed_step_mps": payload["speed_step_mps"]}),
        curve,
        payload["grid_scale"],
        signal_events(route),
        corridor,
    )
    edges = Edges(
        *(
            np.asarray(values, dtype=EDGE_TYPES[field])
            for field, values in zip(EDGE_TYPES, payload["edges"], strict=True)
        )
    )
    seed, path, waits, timeline, score = samples[index]
    edge_ids = np.frombuffer(b64decode(path), dtype="<i4")
    trace = _render_cycle_trace(
        model, edges, (seed, edge_ids, waits, timeline, score), result["solver"]
    )
    if draws is not None:
        density = vehicle.fuel.density_kg_l
        totals = np.empty((draws, 3))
        for offset in range(draws):
            _, encoded_path, sample_waits, _, sample_score = samples[
                (index + offset) % len(samples)
            ]
            path = np.frombuffer(b64decode(encoded_path), dtype="<i4")
            totals[offset] = (
                edges.time_s[path].sum() + sum(wait[1] for wait in sample_waits),
                (edges.fuel_kg[path].sum() + sum(wait[2] for wait in sample_waits))
                / density,
                sample_score,
            )
        trace["signal_spread"] = signal_spread(totals)
    return trace
