"""Degenerate geometry must solve or fail by naming the true cause.

Coincident distances never come up in ordinary routes, so each case places a
light, stop sign, give-way, limit change, curvature point or road-condition
edge a hair, a millimetre, a centimetre and a metre from another knot and from
the route's start and end. Every case must either find a plan or explain the
interval that blocks it, in the neighbourhood of the placement.
"""

import re

import pytest

from motolab.domain import Route, Settings
from motolab.optimizer import solve
from motolab.storage import BUILTIN, Store

OFFSETS = (0.0, 1e-6, 1e-3, 1e-2, 1.0)
LENGTH = 300.0
DISTANCES = re.compile(r"([0-9]+\.[0-9]+) m")


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def event(kind, distance):
    return {
        "distance_m": distance,
        "kind": kind,
        "source": "probe",
        **({} if kind != "traffic_light" else {"mode": "probabilistic"}),
    }


def route(events=(), limits=(), points=()):
    """A 300 m route with a 8/12/16 m/s band; each limit sets the maximum and half of it the minimum."""
    table = {
        0.0: {
            "distance_m": 0.0,
            "min_speed_mps": 8.0,
            "reference_speed_mps": 12.0,
            "max_speed_mps": 16.0,
        }
    }
    for limit in limits:
        table.setdefault(
            limit["distance_m"], {"distance_m": limit["distance_m"]}
        ).update(
            max_speed_mps=limit["max_speed_mps"],
            min_speed_mps=limit["max_speed_mps"] / 2,
        )
    for point in points:
        table.setdefault(point["distance_m"], {}).update(point)
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": LENGTH,
            "defaults": {
                "elevation_m": 0.0,
                "temperature_k": 293.15,
                "headwind_mps": 0.0,
            },
            "events": list(events),
            "points": [table[distance] for distance in sorted(table)],
        }
    )


def probe(vehicle, built, settings=None, window=None):
    result = solve(built, vehicle, settings or Settings(event_visibility_m=20.0))
    if result["feasible"]:
        return
    reason = result["reason"]
    if window is None:
        pytest.fail(f"unexpected infeasibility: {reason}")
    near = [float(x) for x in DISTANCES.findall(reason)]
    assert any(low <= value <= high for low, high in [window] for value in near), (
        f"the failure does not name the placement: {reason}"
    )


@pytest.mark.parametrize(
    "kind,offset",
    [
        # A give-way adds no mesh knot of its own, so two placements cover it.
        *(("traffic_light", offset) for offset in OFFSETS),
        *(("stop_sign", offset) for offset in OFFSETS),
        *(("give_way", offset) for offset in (0.0, 1e-3)),
    ],
)
def test_an_event_beside_a_limit_change(vehicle, kind, offset):
    probe(
        vehicle,
        route(
            events=[event(kind, 100.0)],
            limits=[
                {"distance_m": 0, "max_speed_mps": 16.0},
                {"distance_m": 100.0 + offset, "max_speed_mps": 11.0},
            ],
        ),
        window=(70.0, 110.0),
    )


@pytest.mark.parametrize("offset", OFFSETS)
def test_a_curvature_point_beside_a_light(vehicle, offset):
    probe(
        vehicle,
        route(
            events=[event("traffic_light", 100.0)],
            points=[{"distance_m": 100.0 + offset, "curvature_per_m": 0.05}],
        ),
        window=(70.0, 110.0),
    )


@pytest.mark.parametrize("offset", OFFSETS)
def test_a_road_condition_edge_beside_a_light(vehicle, offset):
    probe(
        vehicle,
        route(
            events=[event("traffic_light", 100.0)],
            points=[
                {"distance_m": 0.0, "road_condition": "dry"},
                {"distance_m": 100.0 + offset, "road_condition": "wet"},
                {"distance_m": 200.0, "road_condition": "dry"},
            ],
        ),
        window=(70.0, 110.0),
    )


@pytest.mark.parametrize("distance", [0.001, 0.01, 1.0])
def test_a_light_just_after_the_start(vehicle, distance):
    probe(
        vehicle,
        route(events=[event("traffic_light", distance)]),
        window=(0.0, 5.0),
    )


@pytest.mark.parametrize("distance", [0.001, 1.0])
def test_a_light_just_before_the_end(vehicle, distance):
    probe(
        vehicle,
        route(events=[event("traffic_light", LENGTH - distance)]),
        window=(270.0, 300.0),
    )


@pytest.mark.parametrize("distance", [0.001, 299.999])
def test_a_limit_change_at_the_route_edges(vehicle, distance):
    probe(
        vehicle,
        route(
            limits=[
                {"distance_m": 0, "max_speed_mps": 16.0},
                {"distance_m": distance, "max_speed_mps": 11.0},
            ]
        ),
        settings=Settings(event_visibility_m=20.0, start_speed_mps=8.0),
        window=(0.0, 300.0) if distance < 1 else (290.0, 300.0),
    )


def test_the_closest_two_events_still_have_a_plan(vehicle):
    probe(
        vehicle,
        route(
            events=[
                event("stop_sign", 100.0),
                event("traffic_light", 105.0),
            ]
        ),
        window=(70.0, 110.0),
    )


def test_a_short_blocking_interval_is_named_exactly(vehicle):
    # A light a millimetre from the start cannot be launched to, and the
    # reason has to tell the blocked station apart from the one before it.
    result = solve(
        route(events=[event("traffic_light", 0.001)]),
        vehicle,
        Settings(event_visibility_m=20.0),
    )
    assert not result["feasible"]
    match = re.search(
        r"Station ([0-9.]+) m is unreachable from ([0-9.]+) m", result["reason"]
    )
    assert match and match.group(1) != match.group(2), result["reason"]
