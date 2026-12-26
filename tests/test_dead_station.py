"""The infeasibility message must name the deepest dead visibility station.

Infeasibility propagates backward, so every reveal in front of the real cause
is dead too. Reporting the last assignment seen while walking backward blames
the first light's visibility station; the deepest dead reveal is the cause.
"""

import re
from itertools import product
from types import SimpleNamespace

import numpy as np
import pytest

from motor_lab.planning.lights.policy import CyclePolicy, TimedSignal
from motor_lab.planning.lights.pricing import PolicyGraph, Signal
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, Store

STATION = re.compile(r"at the ([0-9.]+) m visibility station")


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def two_lights():
    """A harmless light on the flat and a light halfway down a steep descent.

    On the 40-degree stretch the grade force exceeds grip-limited braking, so
    no speed can stop at the second light. Its closed outcome has no plan, and
    its visibility station is the deepest dead one.
    """
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 400.0,
            "defaults": {
                "elevation_m": 83.0,
                "temperature_k": 293.15,
                "headwind_mps": 0.0,
            },
            "points": [
                {"distance_m": 100.0, "elevation_m": 83.0},
                {"distance_m": 200.0, "elevation_m": 0.0},
                {"distance_m": 400.0, "elevation_m": 0.0},
            ],
            "events": [
                {
                    "distance_m": 50.0,
                    "kind": "traffic_light",
                    "mode": "probabilistic",
                    "source": "test",
                },
                {
                    "distance_m": 160.0,
                    "kind": "traffic_light",
                    "mode": "probabilistic",
                    "source": "test",
                },
            ],
        }
    )


def test_the_reason_names_the_unreachable_light(vehicle):
    result = solve(two_lights(), vehicle, Settings(event_visibility_m=40.0))
    assert not result["feasible"]
    match = STATION.search(result["reason"])
    assert match, result["reason"]
    # The second light is first sighted on the descent, at or after 120 m; the
    # first light's visibility station is around 10 m.
    station = float(match.group(1))
    assert 110.0 <= station < 160.0, result["reason"]


def test_the_deepest_dead_reveal_is_the_reported_one():
    # A two-state walk over five stations with no edge leaving station 3: the
    # second reveal (station 2) is the deepest dead one, and the first reveal
    # is dead only because infeasibility propagates backward.
    tails, heads, costs = [], [], []
    sink = 12
    for station in (0, 1, 2, 4):
        for current, following in product(range(2), repeat=2):
            tails.append(2 * station + current)
            heads.append(2 * (station + 1) + following)
            costs.append(1)
    tails.extend((10, 11))
    heads.extend((sink, sink))
    costs.extend((0, 0))
    edges = SimpleNamespace(
        tails=np.array(tails),
        heads=np.array(heads),
        costs=np.array(costs),
        time_s=np.ones(len(tails)),
        fuel_kg=np.zeros(len(tails)),
    )
    signals = [
        TimedSignal(light, None, 0, 0, float("inf"), 1, 0)
        for light in (Signal(1, 3, 0.25, 1), Signal(2, 4, 0.75, 1))
    ]
    graph = PolicyGraph(edges, 2, 0, sink, np.array([True, False]))
    policy = CyclePolicy(graph, np.arange(6), np.array([0.0, 1.0]), signals, 3, 1)
    policy.backward()
    assert policy.dead_reveal == 2
