"""After the whole speed grid, finer steps look only near the best plan."""

import numpy as np
import pytest

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning import refine, route_model
from motor_lab.planning.edges import Corridor, Edges
from motor_lab.planning.route_model import RouteModel
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory) -> Vehicle:
    return Store(tmp_path_factory.mktemp("store")).vehicle("haojue-chopper-road-150")


def hilly(events: list[dict], waves: list[dict] | None = None, length=700) -> Route:
    points = [
        {"distance_m": x, "elevation_m": 6 * np.sin(x / 150)}
        for x in range(0, length + 1, 100)
    ]
    points[0]["max_speed_mps"] = 50 / 3.6
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": length,
            "points": points,
            "events": events,
            "waves": waves or [],
        }
    )


def test_a_corridor_follows_its_plans():
    slow = np.array([0.0, 100.0]), np.array([0.0, 10.0])
    fast = np.array([0.0, 100.0]), np.array([0.0, 20.0])
    speeds = np.arange(0.0, 25.0)
    inside = Corridor([slow, fast], 1.0).allows([0.0, 25.0, 100.0], speeds)
    # A quarter of the way, constant acceleration gives half the final speed.
    assert [speeds[row].tolist() for row in inside] == [
        [0, 1],
        [4, 5, 6, 9, 10, 11],
        [9, 10, 11, 19, 20, 21],
    ]


def test_the_starting_grid_barely_changes_the_plan(vehicle):
    route = hilly([{"distance_m": 400, "kind": "stop_sign"}])
    scores = []
    for step in (0.5, 2.0):
        settings = Settings(speed_step_mps=step)
        solver = solve(route, vehicle, settings)["solver"]
        assert solver["finest_speed_step_mps"] == refine.FINEST_SPEED_STEP
        assert solver["objective"] < solver["grid_objective"]
        scores.append(solver["objective"])
    assert scores[0] == pytest.approx(scores[1], rel=0.005)


def test_a_corridor_that_does_not_fit_gets_narrower(vehicle, monkeypatch):
    route, settings = hilly([]), Settings(speed_step_mps=1)
    model = RouteModel(route, vehicle, settings, estimate_curve(vehicle.engine))
    plan = np.array([0.0, 100.0, 600.0, 700.0]), np.array([0.0, 12.0, 12.0, 0.35])

    def build() -> tuple[RouteModel, Edges]:
        return refine.build_near(model, route, (), 0.25, 3.0, [plan])

    whole, edges = build()
    assert whole.corridor.margin == 3
    monkeypatch.setattr(route_model, "MAX_TRANSITIONS", len(edges.tails) // 2)
    narrower, fewer = build()
    assert narrower.corridor.margin == 1.5
    assert len(fewer.tails) < len(edges.tails) / 2


def test_lights_in_a_wave_replay_on_the_finer_grid(vehicle):
    """Leaving a red light, the trip follows the plan for the green that began."""
    route = hilly(
        [
            {
                "distance_m": 250,
                "kind": "traffic_light",
                "wave": "A",
                "cycle_s": 40,
                "green_share": 0.4,
            },
            {"distance_m": 500, "kind": "traffic_light", "wave": "A"},
        ],
        [{"name": "A", "speed_mps": 12}],
    )
    settings = Settings(speed_step_mps=1, signal_draws=1000, event_visibility_m=60)
    result = solve(route, vehicle, settings)
    assert result["feasible"], result.get("reason")
    solver = result["solver"]
    assert solver["finest_speed_step_mps"] == refine.FINEST_LIGHT_STEP
    assert result["expected"]["score"] < solver["grid_objective"]
    for key, value in result["signal_spread"]["mean"].items():
        assert value == pytest.approx(result["expected"][key], rel=0.02)
