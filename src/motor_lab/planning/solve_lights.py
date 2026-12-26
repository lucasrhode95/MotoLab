"""Plans for roads with lights whose colour is not known in advance."""

from collections.abc import Sequence
from typing import Any

import numpy as np

from ..physics.torque_curve import TorqueCurve
from ..progress import ProgressCallback, StageProgress
from ..route import Route, RouteEvent
from ..settings import Settings
from ..vehicles import Vehicle
from .edges import WHOLE_ROUTE, Edges, Ends, Profile
from .lights.policy import CyclePolicy
from .lights.pricing import PolicyGraph, price_policy
from .motion import STOP_SPEED
from .refine import FINEST_LIGHT_STEP, build_graph, build_near, finer_steps
from .replay import pack_draws, render_draw, signal_spread
from .route_model import RouteModel
from .score import fuel_cost, time_cost

CORRIDOR_TRIPS = 200  # sampled trips that mark where to look on routes with lights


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


def solve_lights(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent],
    progress: ProgressCallback | None = None,
    ends: Ends = WHOLE_ROUTE,
) -> dict[str, Any]:
    model, edges, metadata, coarsened = build_graph(
        route, vehicle, settings, curve, signals, progress, ends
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

    passes = finer_steps(metadata["speed_step_mps"], FINEST_LIGHT_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        trips = _trip_profiles(model, edges, policy, selected[3])
        near = build_near(model, route, signals, step, margin, trips)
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
        wait_time = sum((row[1] for row in waits), 0.0)
        wait_fuel = sum((row[2] for row in waits), 0.0)
        base_score = (
            edges.costs[path].sum()
            + time_cost(model.score, wait_time, 0.0)
            + fuel_cost(model.score, wait_fuel)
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
    first = render_draw(model, edges, saved[0], solver)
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
        "signal_replay": pack_draws(model, edges, saved),
        "signal_spread": signal_spread(totals),
        "scenarios": {
            "sampled": first,
            "all_green": render_draw(model, edges, opened, solver),
            "worst": render_draw(model, edges, worst, solver),
        },
    }
