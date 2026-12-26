"""Extra fuel of a cold engine at the start of a trip."""

import numpy as np
import pytest
from routes import stop_sign

from motor_lab.physics.engine import cold_engine_excess
from motor_lab.planning import stretches
from motor_lab.planning.solve import solve
from motor_lab.planning.stretches import solve_trip
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle
from motor_lab.vehicles.engine import ColdStart

CELSIUS = 273.15
VEHICLES = [
    "haojue-chopper-road-150",
    "hyundai-hb20-1-6-at-2018",
]


@pytest.fixture(scope="module", params=VEHICLES)
def vehicle(request, tmp_path_factory) -> Vehicle:
    return Store(tmp_path_factory.mktemp("cold")).vehicle(request.param)


def road(length: float, events: tuple[dict, ...] = (), **fields) -> Route:
    point = {"distance_m": 0, "reference_speed_mps": 14, "max_speed_mps": 17}
    return Route.model_validate(
        {"schema_version": 1, "length_m": length, "points": [point | fields]}
        | {"events": events}
    )


@pytest.mark.parametrize("celsius", [-10, 10, 20, 30])
@pytest.mark.parametrize("km", [2, 5, 10])
def test_the_excess_adds_up_to_the_guidebook(celsius, km):
    metres = np.arange(0.5, km * 1000)
    total = (
        sum(cold_engine_excess(ColdStart(), d, celsius + CELSIUS) for d in metres)
        / 1000
    )
    share = 0.6474 - 0.02545 * km - (0.00974 - 0.000385 * km) * celsius
    ratio = 1.47 - 0.009 * celsius
    assert total == pytest.approx(km * share * (ratio - 1), abs=0.002 * km)


def test_the_engine_is_warm_after_thirteen_kilometres():
    assert cold_engine_excess(ColdStart(), 0, 20 + CELSIUS) == pytest.approx(
        0.131, abs=0.001
    )
    assert cold_engine_excess(ColdStart(), 0, CELSIUS) > cold_engine_excess(
        ColdStart(), 0, 20 + CELSIUS
    )
    assert cold_engine_excess(ColdStart(), 13_000, 20 + CELSIUS) == 0


def test_a_cold_start_burns_more_and_fades_with_distance(vehicle):
    stop = stop_sign(700, wait_s=20)
    route = road(1500, (stop,), temperature_k=20 + CELSIUS)
    warm, cold, later = (
        solve(route, vehicle, Settings(speed_step_mps=1, cold_start_m=driven))
        for driven in (None, 0, 6000)
    )
    ratios = [
        trip["summary"]["fuel_l"] / warm["summary"]["fuel_l"] for trip in (cold, later)
    ]
    # About 12% over the first 1.5 km, and 6% from the sixth kilometre on.
    assert ratios == pytest.approx([1.12, 1.06], abs=0.015)
    # A plan's trace carries the same fuel as its total.
    assert cold["telemetry"][-1]["fuel_kg"] == pytest.approx(cold["summary"]["fuel_kg"])


def test_stretches_keep_warming_up(vehicle, monkeypatch):
    monkeypatch.setattr(stretches, "WHOLE_M", 3000)
    monkeypatch.setattr(stretches, "SHORTEST_M", 1500)
    monkeypatch.setattr(stretches, "LONGEST_M", 2500)
    monkeypatch.setattr(stretches, "MAX_WORKERS", 2)
    settings = Settings(speed_step_mps=1, cold_start_m=0)
    route = road(5000)
    trip, whole = solve_trip(route, vehicle, settings), solve(route, vehicle, settings)
    assert stretches.find_cuts(route, settings.step_min_m)
    assert trip["summary"]["fuel_l"] == pytest.approx(
        whole["summary"]["fuel_l"], rel=0.01
    )
