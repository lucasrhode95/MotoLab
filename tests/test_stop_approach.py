"""A light and a point that land a hair apart must not break the plan.

One OSM node can give an event and a speed-limit change or profile sample
millimetres apart. Both move to the same checkpoint on the distance grid.
"""

import json
from pathlib import Path

import pytest

from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, Store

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


ROUNDED_POINT = Path(__file__).parent / "data" / "light_beside_rounded_point.json"


def test_a_light_beside_a_centimetre_rounded_point_can_be_stopped_at(vehicle):
    # 300 m cut of a 37.7 km imported commute. The point at 161.93 m and the
    # light at 161.931604 m come from the same OSM node. The old mesh kept both
    # as checkpoints; no car can stop inside that 1.6 mm sliver, so every amber
    # and red clock state died.
    route = Route.model_validate(json.loads(ROUNDED_POINT.read_text()))
    result = solve(
        route,
        vehicle,
        Settings(start_speed_mps=13.0, finish="rolling"),
    )
    assert result["feasible"], result.get("reason")
    assert result["solver"]["name"] == "Backward signal cycle policy"
