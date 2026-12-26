"""Graphs that start coarse and get finer near the best plan."""

from collections.abc import Sequence
from typing import Any

from ..physics.torque_curve import TorqueCurve
from ..progress import ProgressCallback
from ..route import Route, RouteEvent
from ..settings import Settings
from ..vehicles import Vehicle
from .automatic import AutomaticModel
from .edges import WHOLE_ROUTE, Corridor, Edges, Ends, GridTooLarge, Profile
from .manual import ManualModel
from .route_model import RouteModel
from .shortest_path import PathProblem, PathSolution, solve_path

MAX_SPEED_STEP = 4.0  # m/s. Coarsest grid tried automatically for long routes.
# After the whole grid, passes with finer steps look only near the best plan.
FINEST_SPEED_STEP = 0.0625  # m/s
FINEST_LIGHT_STEP = 0.125  # m/s. Routes with lights gain little beyond this.
STEP_DIVISION = 4  # how much finer each pass may be than the one before
MIN_CORRIDOR = 0.75  # m/s
CORRIDOR_STEPS = 3  # steps of the previous grid kept on either side of its plan


def model_type(vehicle: Vehicle) -> type[RouteModel]:
    kinds = {"manual": ManualModel, "automatic": AutomaticModel}
    return kinds[vehicle.drivetrain.kind]


def build_graph(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent] = (),
    progress: ProgressCallback | None = None,
    ends: Ends = WHOLE_ROUTE,
) -> tuple[RouteModel, Edges | None, dict[str, Any], float | None]:
    # Long routes coarsen the speed grid until the graph fits in memory.
    step, coarsened_to = settings.speed_step_mps, None
    grid_scale = 1.0
    while True:
        grid_settings = settings.model_copy(update={"speed_step_mps": step})
        model = model_type(vehicle)(
            route, vehicle, grid_settings, curve, grid_scale, signals, ends=ends
        )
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


def best_path(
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


def build_near(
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
        near = type(model)(
            route,
            model.vehicle,
            settings,
            model.curve,
            signals=signals,
            corridor=Corridor(plans, margin),
            ends=model.ends,
        )
        try:
            edges = near.build()
        except GridTooLarge:
            margin /= 2
            continue
        return None if edges is None else (near, edges)
    return None


def finer_steps(step: float, finest: float) -> list[tuple[float, float]]:
    """The speed step and corridor margin of each pass after a grid."""
    passes = []
    while step > finest:
        finer = max(finest, step / STEP_DIVISION)
        passes.append((finer, max(MIN_CORRIDOR, CORRIDOR_STEPS * step)))
        step = finer
    return passes
