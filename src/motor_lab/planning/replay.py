"""Sampled trips through the lights: saving, replaying and summing them up."""

from base64 import b64decode, b64encode
from dataclasses import replace
from json import dumps, loads
from typing import Any
from zlib import compress, decompress

import numpy as np

from ..physics.torque_curve import TorqueCurve
from ..route import Route
from ..settings import Settings
from ..vehicles import Vehicle
from .edges import EDGE_TYPES, WHOLE_ROUTE, Corridor, Edges, Ends, Wait
from .lights.events import signal_events
from .refine import model_type
from .route_model import RouteModel
from .trace import path_rows, plan_result

# Seed, edge ids, stops (station, seconds, fuel, engine off), lights and score.
SampledTrip = tuple[int, np.ndarray, list, list, float]


def render_draw(
    model: RouteModel, edges: Edges, sample: SampledTrip | None, solver: dict[str, Any]
) -> dict[str, Any]:
    if sample is None:
        return {
            "feasible": False,
            "reason": "The sampled policy replays did not find a trip that reached every light on green.",
        }
    seed, path, waits, signals, value = sample
    rows, signal_waits = path_rows(model, edges, path), {}
    for station, *wait in waits:
        wait = signal_waits[station] = Wait(*wait)
        row = rows[station]
        rows[station] = replace(
            row, time_s=row.time_s + wait.seconds, fuel_kg=row.fuel_kg + wait.fuel_kg
        )
    return {
        **plan_result(model, rows, signal_waits),
        "solver": {**solver, "objective": value},
        "signal_seed": seed,
        "signal_timeline": signals,
    }


def pack_draws(model: RouteModel, edges: Edges, samples: list[SampledTrip]) -> str:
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
            level=3,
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


def replay_draw(
    result: dict[str, Any],
    index: int,
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    *,
    draws: int | None = None,
    ends: Ends = WHOLE_ROUTE,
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
    model = model_type(vehicle)(
        route,
        vehicle,
        settings.model_copy(update={"speed_step_mps": payload["speed_step_mps"]}),
        curve,
        payload["grid_scale"],
        signal_events(route),
        corridor,
        ends,
    )
    edges = Edges(
        *(
            np.asarray(values, dtype=EDGE_TYPES[field])
            for field, values in zip(EDGE_TYPES, payload["edges"], strict=True)
        )
    )
    seed, path, waits, timeline, score = samples[index]
    edge_ids = np.frombuffer(b64decode(path), dtype="<i4")
    trace = render_draw(
        model, edges, (seed, edge_ids, waits, timeline, score), result["solver"]
    )
    if draws is not None:
        chosen = (index + np.arange(draws)) % len(samples)
        trace["signal_spread"] = signal_spread(draw_totals(archive, vehicle)[chosen])
    return trace


def draw_totals(archive: str, vehicle: Vehicle) -> np.ndarray:
    """Time, litres and score of every sampled trip in a replay archive."""
    payload = loads(decompress(b64decode(archive)))
    time, fuel = (
        np.asarray(payload["edges"][list(EDGE_TYPES).index(field)])
        for field in ("time_s", "fuel_kg")
    )
    totals = np.empty((len(payload["samples"]), 3))
    for row, (_, path, waits, _, score) in zip(totals, payload["samples"]):
        used = np.frombuffer(b64decode(path), dtype="<i4")
        row[:] = (
            time[used].sum() + sum(wait[1] for wait in waits),
            (fuel[used].sum() + sum(wait[2] for wait in waits))
            / vehicle.fuel.density_kg_l,
            score,
        )
    return totals
