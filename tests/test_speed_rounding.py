"""Rounding to the speed grid must not slow a plan down or make it infeasible."""

import pytest

from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle

CAR = "hyundai-hb20-1-6-at-2018"


@pytest.fixture(scope="module")
def car(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("rounding")).vehicle(CAR)


def flat(length_m: float) -> Route:
    return Route.model_validate(
        {"schema_version": 1, "length_m": length_m, "points": []}
    )


def seconds_to(vehicle: Vehicle, speed_mps: float, length_m: float) -> float:
    settings = Settings(
        objective="performance", finish="rolling", high_rpm_threshold=1.0
    )
    result = solve(flat(length_m), vehicle, settings)
    pulls = [row for row in result["plan"] if row["load"] > 0.999]
    assert len(pulls) > 5
    return next(
        row["time_s"] for row in result["telemetry"] if row["speed_mps"] >= speed_mps
    )


def test_a_full_throttle_run_is_not_slowed_by_the_grid(car):
    # The vehicle's own physics need about 10.8 s. Rounding each interval down
    # to a grid speed once took it past 16 s.
    assert seconds_to(car, 100 / 3.6, 400) < 13.5


def test_a_mild_stop_works_on_the_coarsest_grid(car):
    # A half-metre launch cell cannot gain 2 m/s, so the lowest speeds stay
    # fine. This route was once reported as impossible to drive.
    heights = {0: 0, 156.28: 1.95, 263.11: 0.49}
    route = flat(408.62).model_dump() | {
        "points": [{"distance_m": x, "elevation_m": z} for x, z in heights.items()],
        "events": [{"distance_m": 164, "kind": "stop_sign"}],
    }
    settings = Settings(speed_step_mps=2, step_min_m=0.5)
    result = solve(Route.model_validate(route), car, settings)
    assert result["feasible"], result["reason"]
