"""Long trips, planned in stretches that meet on open road."""

from dataclasses import replace
from itertools import pairwise
from json import dumps

import numpy as np
import pytest

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning import stretches
from motor_lab.planning.solve import solve
from motor_lab.planning.stretches import (
    Stretch,
    cut_route,
    find_cuts,
    replay_trip,
    solve_trip,
)
from motor_lab.road import RouteLookup
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle

QUICK = Settings(speed_step_mps=1, signal_draws=200, initial_fuel_l=5)


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory) -> Vehicle:
    store = Store(tmp_path_factory.mktemp("stretches"))
    return store.vehicle("haojue-chopper-road-150")


@pytest.fixture(autouse=True)
def short_stretches(monkeypatch) -> None:
    """Cut routes of a few kilometres, to keep the solves quick."""
    monkeypatch.setattr(stretches, "WHOLE_M", 3000)
    monkeypatch.setattr(stretches, "SHORTEST_M", 1500)
    monkeypatch.setattr(stretches, "LONGEST_M", 2500)
    monkeypatch.setattr(stretches, "MAX_WORKERS", 2)
    stretches._kept.clear()


def light(distance: float, **fields) -> dict:
    return {"distance_m": distance, "kind": "traffic_light", **fields}


def hilly(length: float, events: list[dict] = [], **fields) -> Route:
    points = [
        {
            "distance_m": distance,
            "elevation_m": 15 * np.sin(distance / 400),
            "reference_speed_mps": 16 if (distance // 1000) % 2 else 19,
            "max_speed_mps": 22,
        }
        for distance in np.arange(0, length + 1, 200.0)
    ]
    return Route.model_validate(
        {"schema_version": 1, "length_m": length, "points": points, "events": events}
        | fields
    )


def test_a_short_route_is_not_cut():
    assert find_cuts(hilly(3000), 1) == []


def test_cuts_stay_clear_of_lights_and_waves():
    events = [light(d) for d in (2400, 4200, 6100)]
    events += [light(d, wave="A") for d in (8000, 9900)]
    route = hilly(14_000, events, waves=[{"name": "A", "speed_mps": 15}])
    cuts = find_cuts(route, 1)
    assert cuts
    for cut in cuts:
        assert min(abs(cut.at_m - event.distance_m) for event in route.events) >= 500
        assert not 8000 < cut.at_m < 9900
        assert cut.start_m < cut.at_m < cut.end_m
        inside = [e for e in route.events if cut.start_m <= e.distance_m <= cut.end_m]
        assert not inside


def test_a_busy_route_is_not_cut():
    events = [light(distance) for distance in range(500, 14_000, 700)]
    assert find_cuts(hilly(14_000, events), 1) == []


def test_a_stretch_keeps_the_road_it_covers():
    points = [
        {"distance_m": 0, "elevation_m": 0, "max_speed_mps": 20},
        {"distance_m": 900, "min_speed_mps": 10, "min_speed_off": "after"},
        {
            "distance_m": 1500,
            "elevation_m": 30,
            "road_condition": "wet",
            "rain_age_hours": 1,
        },
        {"distance_m": 2600, "max_speed_mps": 15, "min_speed_mps": 5},
        {"distance_m": 4000, "elevation_m": 10, "road_condition": "dry"},
    ]
    events = [light(2500), {"distance_m": 3500, "kind": "stop_sign"}]
    route = hilly(5000, events, points=points)
    whole = RouteLookup(route)
    part = RouteLookup(cut_route(route, Stretch(2000, 3000)))
    for distance in np.linspace(0, 999, 40):
        here, there = part.at(distance), whole.at(2000 + distance)
        assert here.band == there.band
        assert here.elevation_m == pytest.approx(there.elevation_m)
        assert here.grade_sin == pytest.approx(there.grade_sin)
        assert part.rain_age_at(distance) == whole.rain_age_at(2000 + distance)
    assert [event.distance_m for event in part.events] == [500]


def check_joined(trip: dict, route: Route) -> None:
    """The stretches meet: no jump in distance, time, speed or gear."""
    plan, telemetry = trip["plan"], trip["telemetry"]
    assert plan[0]["start_distance_m"] == 0
    assert plan[-1]["end_distance_m"] == pytest.approx(route.length_m)
    for before, after in pairwise(plan):
        assert after["start_distance_m"] == pytest.approx(before["end_distance_m"])
        assert after["start_speed_mps"] == pytest.approx(
            before["end_speed_mps"], abs=1e-5
        )
    for key in ("time_s", "distance_m", "fuel_kg"):
        assert np.all(np.diff([sample[key] for sample in telemetry]) >= -1e-9)
    summary = trip["summary"]
    assert telemetry[-1]["time_s"] == pytest.approx(summary["travel_time_s"])
    assert telemetry[-1]["fuel_kg"] == pytest.approx(summary["fuel_kg"])
    assert summary["distance_m"] == pytest.approx(route.length_m)


def test_a_cut_plan_is_as_good_as_a_whole_one(vehicle):
    route = hilly(6000, [{"distance_m": 2900, "kind": "stop_sign"}])
    whole = solve(route, vehicle, QUICK)
    stages = []
    cut = solve_trip(
        route, vehicle, QUICK, progress=lambda *report: stages.append(report)
    )
    check_joined(cut, route)
    assert "stretches joined" in cut["solver"]["name"]
    assert cut["solver"]["objective"] == pytest.approx(
        whole["solver"]["objective"], rel=0.005
    )
    for key in ("travel_time_s", "fuel_l"):
        assert cut["summary"][key] == pytest.approx(whole["summary"][key], rel=0.02)
    assert stages[-1][0] == "stretches" and stages[-1][1] == stages[-1][2]


def test_lights_in_separate_stretches_keep_their_statistics(vehicle):
    route = hilly(6000, [light(1000), light(4900)])
    curve = estimate_curve(vehicle.engine)
    trip = solve_trip(route, vehicle, QUICK, curve=curve)
    whole = solve(route, vehicle, QUICK, curve=curve)
    assert trip["stretches"]
    for name in ("travel_time_s", "fuel_l"):
        assert trip["expected"][name] == pytest.approx(
            whole["expected"][name], rel=0.02
        )
        assert trip["signal_spread"]["mean"][name] == pytest.approx(
            trip["expected"][name], rel=0.03
        )
    for scenario in trip["scenarios"].values():
        check_joined(scenario, route)
        assert [s["distance_m"] for s in scenario["signal_timeline"]] == [1000, 4900]
    replay = replay_trip(trip, 7, route, vehicle, QUICK, curve, draws=20)
    check_joined(replay, route)
    assert replay["signal_spread"]["draws"] == 20
    first = replay_trip(trip, 0, route, vehicle, QUICK, curve)
    assert first["summary"] == trip["scenarios"]["sampled"]["summary"]


def test_a_stretch_that_misses_its_end_is_planned_with_the_next(vehicle, monkeypatch):
    route = hilly(6000)
    first = stretches._Planner._meetings

    def out_of_reach(planner, cuts, hurry):
        """No motorcycle gets there at 140 km/h in first gear."""
        (distance, _), *others = first(planner, cuts, hurry)
        return [(distance, stretches.State(39.0, 1)), *others]

    monkeypatch.setattr(stretches._Planner, "_meetings", out_of_reach)
    trip = solve_trip(route, vehicle, QUICK)
    assert trip["feasible"]
    check_joined(trip, route)


def test_a_cut_after_a_sharp_curve_is_still_found(vehicle):
    route = hilly(6000)
    cut = find_cuts(route, 1)[0]
    curve = [
        point.model_copy(update={"curvature_per_m": 0.03})
        if abs(point.distance_m - cut.start_m) < 150
        else point
        for point in route.points
    ]
    route = route.model_copy(update={"points": curve})
    road = cut_route(route, Stretch(cut.start_m, cut.end_m))
    curve = estimate_curve(vehicle.engine)
    trip = stretches._solve_window(road, vehicle, QUICK, curve, stretches.WHOLE_ROUTE)
    assert trip["feasible"]
    assert trip["plan"][0]["start_speed_mps"] < 16


def test_an_automatic_joins_its_stretches(tmp_path):
    car = Store(tmp_path).vehicle("hyundai-hb20-1-6-at-2018")
    route = hilly(6000)
    trip = solve_trip(route, car, QUICK)
    check_joined(trip, route)
    gears = [step["gear"] for step in trip["plan"]]
    changes = sum(a != b for a, b in pairwise(gears))
    assert len(trip["shifts"]) == changes


def test_an_arrival_target_works_as_on_a_whole_route(vehicle):
    route = hilly(6000)
    usual = solve(route, vehicle, QUICK)["summary"]["travel_time_s"]
    route = route.model_copy(update={"time_goal_s": 0.93 * usual})
    whole, cut = solve(route, vehicle, QUICK), solve_trip(route, vehicle, QUICK)
    assert cut["summary"]["travel_time_s"] < 0.97 * usual
    assert cut["summary"]["travel_time_s"] == pytest.approx(
        whole["summary"]["travel_time_s"], rel=0.01
    )
    assert cut["goal"]["target_s"] == 0.93 * usual


def test_a_trip_beyond_the_tank_asks_for_a_fuel_stop(vehicle):
    settings = QUICK.model_copy(update={"initial_fuel_l": 0.1})
    trip = solve_trip(hilly(6000), vehicle, settings)
    assert trip["fuel_stop"]["start_l"] == 0.1
    assert trip["fuel_stop"]["needed_l"] > 0.1


def test_an_edit_only_replans_the_stretch_it_touches(vehicle, monkeypatch):
    route = hilly(6000, [light(5000)])
    planned = []
    keep = stretches._keep
    monkeypatch.setattr(
        stretches, "_keep", lambda key, trip: (planned.append(key), keep(key, trip))
    )
    first = dumps(solve_trip(route, vehicle, QUICK))
    assert len(planned) >= 3

    planned.clear()
    assert dumps(solve_trip(route, vehicle, QUICK)) == first
    assert not planned

    points = [
        point.model_copy(update={"reference_speed_mps": 14})
        if point.distance_m == 200
        else point
        for point in route.points
    ]
    edited = route.model_copy(update={"points": points})
    reused = dumps(solve_trip(edited, vehicle, QUICK))
    assert len(planned) == 1

    stretches._kept.clear()
    assert dumps(solve_trip(edited, vehicle, QUICK)) == reused != first


def test_a_plan_is_reused_only_for_the_same_job(vehicle):
    road, curve = hilly(2000), estimate_curve(vehicle.engine)
    job = (stretches._solve_stretch, road, vehicle, QUICK, curve, (None, None))
    key = stretches._job_key(*job)
    assert key == stretches._job_key(*job)
    others = [
        stretches._solve_window,
        hilly(2200),
        vehicle.model_copy(update={"name": "Other"}),
        QUICK.model_copy(update={"signal_seed": 1}),
        replace(curve, max_torque_nm=curve.max_torque_nm + 1),
        (stretches.State(15.0, 4), None),
    ]
    for position, other in enumerate(others):
        changed = [*job[:position], other, *job[position + 1 :]]
        assert stretches._job_key(*changed) != key
