"""Plan trips of any length: long routes in stretches that meet while cruising.

One graph of a whole long route would not fit in memory. A plan only looks a
kilometre or two ahead, though, so the route is cut far from lights and stops.
A short solve around each cut finds the speed and gear that suit the road there.
Each stretch then starts and ends in those states, and the plans join up.

Plans of stretches are kept in memory. After an edit, only the stretches that
changed are planned again.
"""

import os
from base64 import b64decode, b64encode
from collections import OrderedDict
from collections.abc import Callable, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from hashlib import sha256
from itertools import pairwise
from json import dumps, loads
from math import sqrt
from typing import Any
from zlib import compress, decompress

import numpy as np

from ..physics.torque_curve import TorqueCurve, estimate_curve
from ..progress import ProgressCallback, StageProgress
from ..road import ENV_FIELDS, SPEED_FIELDS, RouteLookup, off_field
from ..route import Point, Route
from ..settings import Settings
from ..vehicles import Vehicle
from .edges import WHOLE_ROUTE, Ends, State
from .mesh import grid_point, grid_route
from .replay import draw_totals, replay_draw, signal_spread
from .solve import solve

WHOLE_M = 25_000  # Routes up to this length are planned in one piece.
SHORTEST_M, LONGEST_M = 10_000, 20_000  # Stretches, where the road allows it.
CLEAR_M = 500  # Road without lights or stops needed on both sides of a cut.
WINDOW_M = 2000  # Road looked at on each side of a cut to find its speed.
EDGE_M = 50  # Smallest distance from there to a light or stop.
MAX_WORKERS = 4  # Each one may need 2 GB of memory.
KEPT_PLANS = 500  # A trip of 1,000 km takes about 150.

Trip = dict[str, Any]

# Packed plans of stretches by what they depend on, the last used at the end.
_kept: OrderedDict[bytes, str] = OrderedDict()


@dataclass(frozen=True, slots=True)
class Cut:
    """Where two stretches could meet, and the clear road to look at around it."""

    at_m: float
    start_m: float
    end_m: float


@dataclass(frozen=True, slots=True)
class Stretch:
    """Part of the route, planned on its own."""

    start_m: float
    end_m: float
    ends: Ends = WHOLE_ROUTE
    goal_s: float | None = None
    seed: int = 0


def solve_trip(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    *,
    curve: TorqueCurve | None = None,
    progress: ProgressCallback | None = None,
) -> Trip:
    """Plan a route of any length."""
    curve = curve or estimate_curve(vehicle.engine)
    gridded = grid_route(route, settings.step_min_m)
    cuts = find_cuts(gridded, settings.step_min_m)
    if not cuts:
        return solve(route, vehicle, settings, curve=curve, progress=progress)
    workers = max(1, min(MAX_WORKERS, (os.cpu_count() or 2) // 2, len(cuts) + 1))
    jobs = 2 * len(cuts) + 1
    stage = StageProgress(progress, "stretches", (2 if route.time_goal_s else 1) * jobs)
    with ProcessPoolExecutor(workers) as pool:
        planner = _Planner(pool, gridded, vehicle, settings, curve, stage)
        trip = planner.plan(cuts)
        if trip["feasible"] and route.time_goal_s:
            seconds = _expected(trip)["travel_time_s"]
            if seconds > route.time_goal_s:
                trip = planner.plan(cuts, hurry=route.time_goal_s / seconds)
    stage.finish()
    return trip


def find_cuts(route: Route, step: float) -> list[Cut]:
    """Cuts of a long route, all on open road between lights and stops."""
    if route.length_m <= WHOLE_M:
        return []
    busy = [(0.0, 0.0), (route.length_m, route.length_m)]
    waves = {}
    for event in route.events:
        if event.may_stop:
            busy.append((event.distance_m, event.distance_m))
        if event.wave:
            waves.setdefault(event.wave, []).append(event.distance_m)
    # Lights in a wave share their timing, so they stay in one stretch.
    busy += [(min(lights), max(lights)) for lights in waves.values()]
    roads, reached = [], 0.0
    for begin, end in sorted(busy):
        if begin - reached >= 2 * CLEAR_M:
            roads.append((reached + CLEAR_M, begin - CLEAR_M))
        reached = max(reached, end)

    cuts, start = [], 0.0
    while route.length_m - start > LONGEST_M + SHORTEST_M:
        nearest, farthest = start + SHORTEST_M, start + LONGEST_M
        ahead = [(max(low, nearest), high) for low, high in roads if high >= nearest]
        within = [min(high, farthest) for low, high in ahead if low <= farthest]
        if not ahead:
            break
        start = grid_point(max(within) if within else ahead[0][0], step, route.length_m)
        if route.length_m - start < SHORTEST_M:
            break
        low, high = next(road for road in roads if road[0] - 1 <= start <= road[1] + 1)
        low, high = low - CLEAR_M + EDGE_M, high + CLEAR_M - EDGE_M
        window = max(low, start - WINDOW_M), min(high, start + WINDOW_M)
        cuts.append(Cut(start, *(grid_point(x, step, route.length_m) for x in window)))
    return cuts


def cut_route(route: Route, stretch: Stretch) -> Route:
    """The road, targets and events of a stretch, with distances from its start."""
    start, end = stretch.start_m, stretch.end_m
    lookup = RouteLookup(route)
    points = {
        round(point.distance_m - start, 6): point.model_dump(exclude_none=True)
        for point in route.points
        if start <= point.distance_m <= end
    }
    for distance, edge in ((0.0, "after"), (round(end - start, 6), "before")):
        point = points.setdefault(distance, {})
        for field in ENV_FIELDS:
            if field in lookup.series:
                value = lookup.series[field].at(start + distance)[0]
                point.setdefault(field, value)
        for field in SPEED_FIELDS:
            target = lookup.speed.get(field)
            if target is None or field in point:
                continue
            # A target's value holds from the last point before the cut.
            value = target.at(start + distance)
            if value is not None and edge == "after":
                point[field] = value
            elif value is None:
                point[field] = target.last_value(start + distance)
                point[off_field(field)] = edge
    if lookup.conditions and "road_condition" not in points[0.0]:
        age = lookup.rain_age_at(start)
        points[0.0]["road_condition"] = "dry" if age is None else "wet"
        if age is not None:
            points[0.0]["rain_age_hours"] = age
    events = [
        event.model_copy(update={"distance_m": round(event.distance_m - start, 6)})
        for event in route.events
        if start < event.distance_m < end
    ]
    used = {event.wave for event in events}
    return route.model_copy(
        update={
            "length_m": round(end - start, 6),
            "points": [
                Point.model_validate({**values, "distance_m": distance})
                for distance, values in sorted(points.items())
            ],
            "events": events,
            "waves": [wave for wave in route.waves if wave.name in used],
            "name": None,
            "source": "",
            "track": [],
            "waypoints": [],
            "time_goal_s": stretch.goal_s,
        }
    )


def _stretch_settings(settings: Settings, stretch: Stretch) -> Settings:
    begin, end = stretch.ends
    changes = {"signal_seed": (settings.signal_seed + stretch.seed) % 2**32}
    if begin:
        changes["start_speed_mps"] = begin.speed_mps
    if end:
        changes["finish"] = "rolling"
    if settings.cold_start_m is not None:
        changes["cold_start_m"] = settings.cold_start_m + stretch.start_m
    return settings.model_copy(update=changes)


def _solve_stretch(
    road: Route, vehicle: Vehicle, settings: Settings, curve: TorqueCurve, ends: Ends
) -> Trip:
    """Plan one stretch. Runs in its own process."""
    return solve(road, vehicle, settings, curve=curve, ends=ends)


def _solve_window(
    road: Route, vehicle: Vehicle, settings: Settings, curve: TorqueCurve, ends: Ends
) -> Trip:
    """Plan the road around a cut, coming at a plausible speed."""
    usual = _cruising_speed(road)
    # In a sharp curve or up a steep hill, the usual speed can be impossible.
    for share in (1, 0.75, 0.5):
        changes = {"start_speed_mps": share * usual, "finish": "rolling"}
        trip = _solve_stretch(
            road, vehicle, settings.model_copy(update=changes), curve, ends
        )
        if trip["feasible"]:
            break
    return trip


def _expected(trip: Trip) -> dict[str, Any]:
    """Averages over the lights, or the only trip there is."""
    return trip.get("expected") or trip["summary"]


class _Planner:
    """Plans the stretches of one route in a pool of processes."""

    def __init__(
        self,
        pool: ProcessPoolExecutor,
        route: Route,
        vehicle: Vehicle,
        settings: Settings,
        curve: TorqueCurve,
        stage: StageProgress,
    ):
        self.pool = pool
        self.route = route
        self.vehicle = vehicle
        self.settings = settings
        self.curve = curve
        self.stage = stage
        self.done = 0
        # Seconds per metre by the middle of each piece planned without a target.
        self.pace = {}

    def plan(self, cuts: Sequence[Cut], hurry: float | None = None) -> Trip:
        """The joined plan. ``hurry`` is the share of the usual time to take."""
        meetings = self._meetings(cuts, hurry)
        solved = {}
        for last_try in (False, True):
            bounds = [(0.0, None), *meetings, (self.route.length_m, None)]
            stretches = [
                self._with_goal(
                    Stretch(start, end, (begin, finish), seed=int(start)), hurry
                )
                for (start, begin), (end, finish) in pairwise(bounds)
            ]
            new = [stretch for stretch in stretches if stretch not in solved]
            solved.update(zip(new, self._solve(new, _solve_stretch)))
            failed = [s for s in stretches if not solved[s]["feasible"]]
            if not failed:
                break
            if last_try or not meetings:
                span = f"km {failed[0].start_m / 1000:.1f} and {failed[0].end_m / 1000:.1f}"
                trip = solved[failed[0]]
                return {**trip, "reason": f"Between {span}: {trip['reason']}"}
            # The state at a cut can be out of reach on the coarser grid of a
            # whole stretch. Plan such a stretch together with the next one.
            ends = {stretch.end_m for stretch in failed}
            if self.route.length_m in ends:
                ends.add(meetings[-1][0])
            meetings = [meeting for meeting in meetings if meeting[0] not in ends]
        trips = [solved[stretch] for stretch in stretches]
        trip = _join_plans(
            self.route, self.vehicle, self.settings, self.curve, stretches, trips
        )
        fuel = _expected(trip)["fuel_l"]
        tank = self.settings.fuel_in_tank_l(self.vehicle)
        if tank is not None and fuel > tank:
            # Refusing the plan would help nobody: a long trip can stop for fuel.
            trip["fuel_stop"] = {"needed_l": fuel, "start_l": tank}
        return trip

    def _meetings(
        self, cuts: Sequence[Cut], hurry: float | None
    ) -> list[tuple[float, State]]:
        """Where the stretches meet, with the speed and gear that suit the road."""
        windows = [
            self._with_goal(Stretch(cut.start_m, cut.end_m), hurry) for cut in cuts
        ]
        meetings = [
            self._meeting(trip, cut)
            for cut, trip in zip(cuts, self._solve(windows, _solve_window))
        ]
        return [meeting for meeting in meetings if meeting]

    def _meeting(self, trip: Trip, cut: Cut) -> tuple[float, State] | None:
        """The station nearest a cut where no gear or clutch is changing.

        Without one the stretches are not cut there.
        """
        if not trip["feasible"]:
            return None
        automatic = self.vehicle.drivetrain.kind == "automatic"
        steady = []
        for before, after in pairwise(trip["plan"]):
            same = all(before[key] == after[key] for key in ("gear", "clutch"))
            if same and not before["shifting"] and not after["shifting"]:
                engaged = automatic or before["clutch"]
                gear = before["gear"] if engaged else -before["gear"]
                state = State(round(after["start_speed_mps"], 6), gear)
                steady.append((cut.start_m + after["start_distance_m"], state))
        return min(steady, key=lambda station: abs(station[0] - cut.at_m), default=None)

    def _with_goal(self, stretch: Stretch, hurry: float | None) -> Stretch:
        if hurry is None:
            return stretch
        middle = (stretch.start_m + stretch.end_m) / 2
        pace = self.pace[min(self.pace, key=lambda known: abs(known - middle))]
        seconds = hurry * pace * (stretch.end_m - stretch.start_m)
        return replace(stretch, goal_s=seconds)

    def _solve(
        self, stretches: Sequence[Stretch], task: Callable[..., Trip]
    ) -> list[Trip]:
        keys, futures = [], {}
        for stretch in stretches:
            road = cut_route(self.route, stretch)
            settings = _stretch_settings(self.settings, stretch)
            job = (road, self.vehicle, settings, self.curve, stretch.ends)
            key = _job_key(task, *job)
            keys.append(key)
            if key in _kept:
                _kept.move_to_end(key)
            else:
                futures[key] = self.pool.submit(task, *job)
        trips = []
        try:
            for key, stretch in zip(keys, stretches):
                if key in futures:
                    trips.append(futures[key].result())
                    _keep(key, trips[-1])
                else:
                    trips.append(_unpack(_kept[key]))
                self.done += 1
                self.stage.advance(self.done)
                if trips[-1]["feasible"] and stretch.goal_s is None:
                    middle = (stretch.start_m + stretch.end_m) / 2
                    seconds = _expected(trips[-1])["travel_time_s"]
                    self.pace[middle] = seconds / (stretch.end_m - stretch.start_m)
        finally:
            for future in futures.values():
                future.cancel()
        return trips


def _job_key(
    task: Callable[..., Trip],
    road: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    ends: Ends,
) -> bytes:
    """Equal for jobs that give the same plan."""
    key = sha256(repr((task.__name__, curve, ends)).encode())
    for model in (road, vehicle, settings):
        key.update(model.model_dump_json().encode())
    return key.digest()


def _keep(key: bytes, trip: Trip) -> None:
    _kept[key] = _pack(trip)
    while len(_kept) > KEPT_PLANS:
        _kept.popitem(last=False)


def _cruising_speed(road: Route) -> float:
    """A plausible speed at the start of a piece of open road."""
    band = RouteLookup(road).band_at(0.0)
    if band is None:
        return 60 / 3.6
    minimum, average, maximum = band
    if average is not None:
        return average
    return (minimum + maximum) / 2 if np.isfinite(maximum) else max(minimum, 60 / 3.6)


def _join_plans(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    stretches: Sequence[Stretch],
    trips: Sequence[Trip],
) -> Trip:
    """One result from the results of all stretches."""
    if not any("expected" in trip for trip in trips):
        return _join_trips(route, stretches, trips)
    shares = [(s.end_m - s.start_m) / route.length_m for s in stretches]
    expected = {
        key: sum(_expected(trip)[key] for trip in trips)
        for key in ("travel_time_s", "fuel_kg", "fuel_l")
    }
    score = sum(
        share * trip["solver"]["objective"] for share, trip in zip(shares, trips)
    )
    evaluation = next(t["expected"]["evaluation"] for t in trips if "expected" in t)
    pieces = [
        {
            "start_m": stretch.start_m,
            "end_m": stretch.end_m,
            "ends": [end and [end.speed_mps, end.gear] for end in stretch.ends],
            "goal_s": stretch.goal_s,
            "seed": stretch.seed,
            "solver": trip["solver"],
            **(
                {"signal_replay": trip["signal_replay"]}
                if "expected" in trip
                else {"trip": _pack(trip)}
            ),
        }
        for stretch, trip in zip(stretches, trips)
    ]
    totals = _all_draws(pieces, shares, vehicle, settings.signal_draws)

    def scenario(name: str) -> Trip:
        parts = [
            trip["scenarios"][name] if "expected" in trip else trip for trip in trips
        ]
        missing = [part for part in parts if not part["feasible"]]
        return missing[0] if missing else _join_trips(route, stretches, parts)

    first = scenario("sampled")
    worst = int(np.argmax(totals[:, 2]))
    result = {
        **first,
        "solver": {**first["solver"], "objective": score},
        "expected": {
            **expected,
            "score": score,
            "evaluation": evaluation,
            **_goal(route, expected["travel_time_s"]),
        },
        "stretches": pieces,
        "signal_spread": signal_spread(totals),
    }
    result["scenarios"] = {
        "sampled": first,
        "all_green": scenario("all_green"),
        "worst": replay_trip(result, worst, route, vehicle, settings, curve),
    }
    return result


def _pack(trip: Trip) -> str:
    data = dumps(trip, separators=(",", ":"), allow_nan=False).encode()
    return b64encode(compress(data, level=3)).decode("ascii")


def _unpack(packed: str) -> Trip:
    return loads(decompress(b64decode(packed)))


def _all_draws(
    pieces: Sequence[dict[str, Any]],
    shares: Sequence[float],
    vehicle: Vehicle,
    draws: int,
) -> np.ndarray:
    """Time, litres and score of every sampled trip along the whole route."""
    totals = np.zeros((draws, 3))
    for piece, share in zip(pieces, shares):
        if "trip" in piece:
            summary = _unpack(piece["trip"])["summary"]
            score = piece["solver"]["objective"]
            rows = np.array([summary["travel_time_s"], summary["fuel_l"], score])
        else:
            rows = draw_totals(piece["signal_replay"], vehicle)
        totals += rows * [1, 1, share]
    return totals


def replay_trip(
    result: Trip,
    index: int,
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    *,
    draws: int | None = None,
) -> Trip:
    """One of the sampled trips of a result, with every interval."""
    if "stretches" not in result:
        return replay_draw(result, index, route, vehicle, settings, curve, draws=draws)
    route = grid_route(route, settings.step_min_m)
    stretches, trips = [], []
    for piece in result["stretches"]:
        ends = tuple(end and State(*end) for end in piece["ends"])
        stretch = Stretch(
            piece["start_m"], piece["end_m"], ends, piece["goal_s"], piece["seed"]
        )
        stretches.append(stretch)
        trips.append(
            _unpack(piece["trip"])
            if "trip" in piece
            else replay_draw(
                piece,
                index,
                cut_route(route, stretch),
                vehicle,
                _stretch_settings(settings, stretch),
                curve,
                ends=ends,
            )
        )
    trip = _join_trips(route, stretches, trips)
    if draws is not None:
        shares = [(s.end_m - s.start_m) / route.length_m for s in stretches]
        totals = _all_draws(result["stretches"], shares, vehicle, settings.signal_draws)
        chosen = (index + np.arange(draws)) % len(totals)
        trip["signal_spread"] = signal_spread(totals[chosen])
    return trip


def _goal(route: Route, seconds: float) -> dict[str, Any]:
    if route.time_goal_s is None:
        return {}
    target = route.time_goal_s
    return {"goal": {"target_s": target, "difference_s": seconds - target}}


SUMS = (
    "distance_m",
    "travel_time_s",
    "fuel_kg",
    "fuel_l",
    "kinetic_delta_j",
    "clutch_slip_s",
    "clutch_slip_j",
    "event_wait_s",
    "engine_off_wait_s",
    "event_stops",
    "start_stop_restarts",
    "restart_fuel_l",
    "unlocked_time_s",
    "clutch_engagements",
    "energy_residual_j",
)
# The keys of a trip that hold a distance, a time or the fuel burned so far.
DISTANCES = ("distance_m", "start_distance_m", "end_distance_m")
CLOCKS = ("time_s", "start_time_s", "arrival_s", "departure_s")


def _new_gear(before: list[dict[str, Any]], trip: Trip) -> int:
    """The gear a trip opens in if it differs and has no shift of its own, or 0.

    An automatic can arrive at a cut in another gear than the next stretch
    expects.
    """
    first = trip["plan"][0]
    if not before or before[-1]["gear"] == first["gear"]:
        return 0
    shifts = trip["shifts"]
    recorded = shifts and shifts[0]["distance_m"] <= first["end_distance_m"]
    return 0 if recorded else first["gear"]


def _join_trips(
    route: Route, stretches: Sequence[Stretch], trips: Sequence[Trip]
) -> Trip:
    """One trip from the trips along each stretch."""
    summaries = [trip["summary"] for trip in trips]
    shares = [(s.end_m - s.start_m) / route.length_m for s in stretches]
    traces = {key: [] for key in ("plan", "telemetry", "rpm_trace", "shifts")}
    timeline = []
    clock = fuel = 0.0
    for stretch, trip in zip(stretches, trips):

        def moved(row: dict[str, Any]) -> dict[str, Any]:
            row = dict(row)
            for key in DISTANCES:
                if key in row:
                    row[key] += stretch.start_m
            for key in CLOCKS:
                if key in row:
                    row[key] += clock
            return row

        if new_gear := _new_gear(traces["plan"], trip):
            row = {"distance_m": stretch.start_m, "time_s": clock}
            traces["shifts"].append({**row, "gear": new_gear})
        for key, rows in traces.items():
            rows.extend(map(moved, trip[key]))
        for sample in traces["telemetry"][-len(trip["telemetry"]) :]:
            sample["fuel_kg"] += fuel
        if stretch is not stretches[-1]:
            # The next stretch opens with this same instant.
            traces["telemetry"].pop()
        for light in trip.get("signal_timeline", ()):
            changes = [[at + clock, colour] for at, colour in light["changes"]]
            timeline.append({**moved(light), "changes": changes})
        clock += trip["summary"]["travel_time_s"]
        fuel += trip["summary"]["fuel_kg"]

    first, last = summaries[0], summaries[-1]
    summary = {
        **{key: sum(item[key] for item in summaries) for key in SUMS},
        "max_speed_mps": max(item["max_speed_mps"] for item in summaries),
        "finish_speed_mps": last["finish_speed_mps"],
        "finish_kinetic_j": last["finish_kinetic_j"],
        "acceleration_to_50_kph_s": first["acceleration_to_50_kph_s"],
        "launch_rpm": first["launch_rpm"],
        "energy_j": {
            key: sum(item["energy_j"][key] for item in summaries)
            for key in first["energy_j"]
        },
    }
    solvers = [trip["solver"] for trip in trips]
    solver = {
        "name": f"{len(trips)} stretches joined",
        "status": "feasible",
        "objective": sum(s * item["objective"] for s, item in zip(shares, solvers)),
        "control_intervals": sum(item["control_intervals"] for item in solvers),
        "speed_step_mps": max(item["speed_step_mps"] for item in solvers),
        "detail": f"The route was planned in {len(trips)} stretches that meet on "
        "open road, at the speed and gear that suit it.",
    }
    if all("finest_speed_step_mps" in item for item in solvers):
        solver["finest_speed_step_mps"] = max(
            item["finest_speed_step_mps"] for item in solvers
        )
    joined = {
        "feasible": True,
        "reason": None,
        **traces,
        "summary": summary,
        "solver": solver,
        **_goal(route, summary["travel_time_s"]),
    }
    if any("signal_seed" in trip for trip in trips):
        joined["signal_seed"] = (
            next(
                trip["signal_seed"] - stretch.seed
                for stretch, trip in zip(stretches, trips)
                if "signal_seed" in trip
            )
            % 2**32
        )
        joined["signal_timeline"] = timeline
    tracked = [trip["speed_tracking"] for trip in trips if "speed_tracking" in trip]
    if tracked:
        moving = max(1e-9, clock - summary["event_wait_s"])
        joined["speed_tracking"] = {
            key: (max if key.startswith("max_") else sum)(item[key] for item in tracked)
            for key in tracked[0]
        }
        integral = joined["speed_tracking"]["tracking_integral"]
        joined["speed_tracking"]["reference_rmse_mps"] = 10 * sqrt(integral / moving)
    return joined
