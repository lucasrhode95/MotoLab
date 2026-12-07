"""A light and a limit change that land a hair apart must not break the plan.

The importer rounds an event to 6 decimals but not a speed-limit change, so one
OSM node can give two mesh knots 2e-7 m apart. The solver then builds a sliver
interval in front of the stop that no speed can cross.
"""

import json
from pathlib import Path

import pytest

from motolab.domain import Route, RouteLookup, Settings
from motolab.optimizer import solve
from motolab.storage import BUILTIN, Store

DATA = Path(__file__).parent / "data" / "light_on_limit_change.json"
MILLIMETRE = 1e-3


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def route_with(**changes):
    return Route.model_validate({**json.loads(DATA.read_text()), **changes})


def test_a_light_on_a_limit_change_has_a_plan(vehicle):
    # 250 m cut of a real route: the light is at 160.405582 m and the mapped limit
    # changes at 160.405581755 m, the same OSM node.
    route = route_with()
    light = route.events[0].distance_m
    change = [point for point in route.points if point.max_speed_mps is not None][-1]
    assert 0 < abs(light - change.distance_m) < MILLIMETRE
    result = solve(route, vehicle, Settings(start_speed_mps=8.0))
    assert result["feasible"], result.get("reason")


@pytest.mark.parametrize("shift", [-4.0, -0.5, 0.5, 4.0])
def test_moving_the_light_still_has_a_plan(vehicle, shift):
    route = route_with()
    event = route.events[0].model_copy(
        update={"distance_m": route.events[0].distance_m + shift}
    )
    moved = route.model_copy(update={"events": [event]})
    result = solve(moved, vehicle, Settings(start_speed_mps=8.0))
    assert result["feasible"], result.get("reason")


def gaps(knots):
    return [right - left for left, right in zip(knots, knots[1:])]


def test_knots_closer_than_a_millimetre_are_merged_and_the_event_stays_exact():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "points": [
                {"distance_m": 0, "reference_speed_mps": 12.0, "max_speed_mps": 16.0},
                {"distance_m": 100.0000002, "max_speed_mps": 11.0},
            ],
            "events": [{"distance_m": 100.0, "kind": "traffic_light"}],
        }
    )
    lookup = RouteLookup(route)
    assert 100.0 in lookup.knots
    assert min(gaps(lookup.knots)) >= MILLIMETRE
    # The limit still changes where the map says, within a millimetre.
    assert lookup.band_at(99.0)[2] == pytest.approx(16.0)
    assert lookup.band_at(101.0)[2] == pytest.approx(11.0)


def test_other_near_duplicate_knots_are_merged_too():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "points": [
                {"distance_m": 0, "elevation_m": 10.0, "reference_speed_mps": 12.0},
                {"distance_m": 50.0, "elevation_m": 11.0},
                {"distance_m": 50.0000001, "elevation_m": 11.0},
                {"distance_m": 300, "elevation_m": 12.0},
            ],
        }
    )
    assert min(gaps(RouteLookup(route).knots)) >= MILLIMETRE


ROUNDED_POINT = Path(__file__).parent / "data" / "light_beside_rounded_point.json"


def test_a_light_beside_a_centimetre_rounded_point_can_be_stopped_at(vehicle):
    # 300 m cut of a 37.7 km imported commute. The importer rounds points to
    # the centimetre but events to six decimals, so the point at 161.93 m and
    # the light at 161.931604 m come from the same OSM node. A car cannot stop
    # inside that 1.6 mm sliver, so every amber and red clock state died.
    route = Route.model_validate(json.loads(ROUNDED_POINT.read_text()))
    light = route.events[0].distance_m
    lookup = RouteLookup(route)
    assert light in lookup.knots
    assert round(light, 2) not in lookup.knots
    result = solve(
        route,
        vehicle,
        Settings(start_speed_mps=13.0, finish="rolling", continuous_speeds="off"),
    )
    assert result["feasible"], result.get("reason")
    assert result["solver"]["name"] == "Backward signal cycle policy"
