"""The best plan for one piece of road."""

from typing import Any

import numpy as np

from ..physics.torque_curve import TorqueCurve, estimate_curve
from ..progress import ProgressCallback, StageProgress
from ..route import Route
from ..settings import Settings
from ..vehicles import Vehicle
from .edges import WHOLE_ROUTE, Ends
from .lights.events import signal_events
from .mesh import grid_route
from .refine import FINEST_SPEED_STEP, best_path, build_graph, build_near, finer_steps
from .solve_lights import solve_lights
from .trace import path_rows, plan_result

MODEL_VERSION = "spatial-physics-v11"
OPTIMIZER_VERSION = "spatial-path-v22"


def _solve_single(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    progress: ProgressCallback | None = None,
    ends: Ends = WHOLE_ROUTE,
) -> dict[str, Any]:
    model, edges, metadata, coarsened_to = build_graph(
        route, vehicle, settings, curve, progress=progress, ends=ends
    )
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**metadata, "name": "Route model", "status": "infeasible"},
        }
    path_stage = StageProgress(progress, "path", 1)
    path_stage.advance(0)
    solution = best_path(model, edges, progress)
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
    rows = path_rows(model, edges, solution.path)
    passes = finer_steps(metadata["speed_step_mps"], FINEST_SPEED_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        plan = np.array([rows[0].v0, *(row.v1 for row in rows)])
        near = build_near(
            model, route, (), step, margin, [(np.array(model.stations), plan)]
        )
        if near is None:
            continue
        finer = best_path(*near, exact=False)
        if finer.path is None or finer.objective >= solver["objective"]:
            continue
        model, edges = near
        rows = path_rows(model, edges, finer.path)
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
    result = plan_result(model, rows)
    summary = result["summary"]
    if (
        summary["fuel_kg"] > model.initial_fuel + 1e-8
        or summary["travel_time_s"] > model.time_limit_s + 1e-7
    ):
        raise RuntimeError("The selected route plan violates its time or fuel limit.")
    return {**result, "solver": solver}


def solve(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    *,
    curve: TorqueCurve | None = None,
    progress: ProgressCallback | None = None,
    ends: Ends = WHOLE_ROUTE,
) -> dict[str, Any]:
    """Plan a route in one piece. Its events move to the checkpoint grid first."""
    route = grid_route(route, settings.step_min_m)
    curve = curve or estimate_curve(vehicle.engine)
    signals = signal_events(route)
    if not signals:
        return _solve_single(route, vehicle, settings, curve, progress, ends)
    return solve_lights(route, vehicle, settings, curve, signals, progress, ends)
