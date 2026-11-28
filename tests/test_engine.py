from math import pi

import numpy as np
import pytest

from motolab.domain import (
    RPM_TO_RAD_S,
    LocalRoad,
    Route,
    RouteLookup,
    Settings,
    Vehicle,
    normalize_route,
)
from motolab.optimizer import Tracking, solve
from motolab.physics import (
    AIR_REFERENCE,
    G,
    engine_output,
    estimate_curve,
    road_loads,
    rpm_per_mps,
)
from motolab.solver_adapter import PathProblem, solve_path
from motolab.storage import BUILTIN, Store, read_route, read_vehicle


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def test_route_lookup_and_terminal_speed_band():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Uneven",
            "length_m": 1000,
            "defaults": {
                "min_speed_mps": 3,
                "reference_speed_mps": 10,
                "max_speed_mps": 20,
            },
            "points": [
                {
                    "distance_m": 120,
                    "elevation_m": 12,
                    "min_speed_mps": 5,
                    "headwind_mps": 6,
                },
                {"distance_m": 650, "temperature_k": 299.15},
                {"distance_m": 1000, "min_speed_mps": 9},
            ],
        }
    )
    lookup = RouteLookup(route)
    assert lookup.at(60).elevation_m == 6
    assert lookup.at(60).grade_sin == 0.1
    assert lookup.at(60).headwind_mps == 3
    assert lookup.at(325).temperature_k == pytest.approx(296.15)
    assert lookup.at(119.999).band == (3, 10, 20)
    assert lookup.at(120).band == (5, 10, 20)
    assert lookup.at(1000).grade_sin == -12 / 880
    with pytest.raises(ValueError, match="outside"):
        lookup.at(1000.01)


@pytest.mark.parametrize(
    "patch, message",
    [
        ({"length_m": 999}, "greater than or equal"),
        ({"points": [{"distance_m": 10, "elevation_m": 20}]}, "Elevation change"),
        ({"points": [{"distance_m": 1010}]}, "distances must increase"),
        ({"points": [{"distance_m": 400, "min_speed_mps": 20}]}, "min < average < max"),
        (
            {"points": [{"distance_m": 500, "pressure_pa": 93000}]},
            "needs both endpoints",
        ),
        (
            {"defaults": {"reference_speed_mps": 12}},
            "needs minimum, average, and maximum",
        ),
    ],
)
def test_invalid_routes(patch, message):
    data = read_route("flat.json").model_dump(exclude_none=True)
    with pytest.raises(ValueError, match=message):
        Route.model_validate({**data, **patch})


def test_route_normalization_and_collisions():
    data = read_route("flat.json").model_dump(exclude_none=True)
    route = Route.model_validate(
        {
            **data,
            "length_m": 1013,
            "points": [
                {"distance_m": 12.5, "elevation_m": 0.5},
                {"distance_m": 30, "headwind_mps": 2},
                {"distance_m": 1010, "temperature_k": 297},
                {"distance_m": 1013, "headwind_mps": 1},
            ],
        }
    )
    nearest = normalize_route(route, Settings(step_m=25))
    assert [p.distance_m for p in nearest.points] == [25, 1013]
    assert nearest.points[0].headwind_mps == 2
    assert nearest.points[-1].temperature_k == 297
    assert route.points[0].distance_m == 12.5
    previous = normalize_route(route, Settings(step_m=25, placement="previous"))
    assert [p.distance_m for p in previous.points] == [0, 25, 1000, 1013]
    following = normalize_route(route, Settings(step_m=25, placement="next"))
    assert [p.distance_m for p in following.points] == [25, 50, 1013]
    conflict = Route.model_validate(
        {
            **data,
            "points": [
                {"distance_m": 12.5, "headwind_mps": 0},
                {"distance_m": 30, "headwind_mps": 2},
            ],
        }
    )
    with pytest.raises(ValueError, match="Conflicting headwind_mps"):
        normalize_route(conflict, Settings())
    maximum = Route.model_validate({**data, "length_m": 250000})
    with pytest.raises(ValueError, match="20,000"):
        normalize_route(maximum, Settings(step_m=5))


def test_engine_anchors_samples_and_bookkeeping(vehicle):
    engine = vehicle.engine
    curve = estimate_curve(engine)
    assert curve.at(6000) == pytest.approx(1.16 * 9.80665)
    assert curve.at(8000) * 8000 * RPM_TO_RAD_S == pytest.approx(11.27 * 735.49875)
    for rpm in range(1500, 9501, 25):
        assert curve.at(rpm) <= curve.max_torque_nm * (1 + 1e-12)
        assert curve.at(rpm) * rpm * RPM_TO_RAD_S <= curve.max_power_w * (1 + 1e-12)
    modified = type(engine).model_validate(
        {
            **engine.model_dump(),
            "samples": [{"rpm": 5000, "power_w": 5000}],
        }
    )
    assert estimate_curve(modified).at(5000) == pytest.approx(
        5000 / (5000 * RPM_TO_RAD_S)
    )
    conflicting = type(engine).model_validate(
        {
            **engine.model_dump(),
            "samples": [{"rpm": 6000, "torque_nm": 3}],
        }
    )
    with pytest.raises(ValueError, match="Conflicting crankshaft"):
        estimate_curve(conflicting)
    sample_only = type(engine).model_validate(
        {
            **engine.model_dump(),
            "peak_power": None,
            "peak_torque": None,
            "samples": [{"rpm": 1500, "torque_nm": 5}, {"rpm": 9500, "torque_nm": 7}],
        }
    )
    assert estimate_curve(sample_only).at(5500) == 6
    assert vehicle.mass_kg(8.1 * vehicle.fuel.density_kg_l, 80) == 208
    dry = Vehicle.model_validate(
        {
            **vehicle.model_dump(),
            "chassis": {
                **vehicle.chassis.model_dump(),
                "mass_basis": "dry",
                "reference_fuel_l": 0,
                "operating_fluids_kg": 1,
            },
        }
    )
    assert dry.mass_kg(3, 50) == 182
    assert read_vehicle(dry.model_dump_json()) == dry


def test_engine_regimes_and_road_loads(vehicle):
    engine, curve = vehicle.engine, estimate_curve(vehicle.engine)
    flat = road_loads(LocalRoad(0, 288.15, 0, None, 0, None), vehicle, 10, 200)
    up = road_loads(LocalRoad(1000, 288.15, 4, 101325, 0.1, None), vehicle, 10, 200)
    down = road_loads(LocalRoad(1000, 288.15, -20, None, -0.1, None), vehicle, 10, 200)
    assert flat.density == AIR_REFERENCE
    assert up.aero_n > flat.aero_n > down.aero_n
    assert up.grade_n == pytest.approx(200 * G * 0.1)
    assert down.grade_n == -up.grade_n and down.aero_n < 0
    assert down.density < flat.density
    expected = 60 * 3.333 * 3.000 * 3.083 / (2 * pi * vehicle.chassis.wheel_radius_m)
    assert rpm_per_mps(vehicle)[0] == pytest.approx(expected)

    def sample(rpm, throttle, coupled=True, running=True, density=AIR_REFERENCE):
        return engine_output(
            engine, curve, rpm, throttle, density, coupled=coupled, running=running
        )

    assert sample(1500, 0).torque_nm == 0
    assert sample(1500, 0).fuel_kg_s == engine.idle_fuel_gps / 1000
    assert sample(6000, 0).torque_nm < 0 < sample(6000, 0).fuel_kg_s
    assert sample(1500, 1, coupled=False).power_w == 0
    assert sample(1500, 1, running=False).fuel_kg_s == 0
    assert sample(6000, 0.5).torque_nm < sample(6000, 1).torque_nm
    assert sample(6000, 1, density=0.8 * AIR_REFERENCE).power_w == pytest.approx(
        0.8 * sample(6000, 1).power_w
    )


@pytest.mark.parametrize("fixture", ["flat", "hills", "uphill", "downhill"])
def test_solver_persists_selected_transitions(fixture, vehicle):
    route = read_route(f"{fixture}.json")

    solution = solve(route, vehicle, Settings())
    assert solution["feasible"]
    assert solution["solver"]["status"] == "optimal"
    summary, plan, telemetry = (
        solution[key] for key in ("summary", "plan", "telemetry")
    )
    assert summary["distance_m"] == route.length_m
    assert len(plan) + 1 == len(telemetry)
    assert plan[0]["start_speed_mps"] == telemetry[0]["speed_mps"] == 0
    assert (
        plan[-1]["end_speed_mps"]
        == telemetry[-1]["speed_mps"]
        == summary["finish_speed_mps"]
    )
    assert summary["fuel_kg"] == pytest.approx(sum(step["fuel_kg"] for step in plan))
    assert summary["travel_time_s"] == pytest.approx(
        sum(step["duration_s"] for step in plan)
    )
    assert summary["fuel_l"] == pytest.approx(
        summary["fuel_kg"] / vehicle.fuel.density_kg_l
    )
    assert abs(summary["energy_residual_j"]) < 1e-6
    for left, right in zip(plan, plan[1:]):
        assert left["end_speed_mps"] == right["start_speed_mps"]
        assert left["end_distance_m"] == right["start_distance_m"]
        assert 0 <= left["brake"] <= 1 + 1e-9
        assert 0 <= left["throttle"] <= 1
    assert telemetry[-1]["fuel_kg"] == summary["fuel_kg"]


def test_solver_reaches_stopped_finish(vehicle):
    route = read_route("flat.json")
    stop = solve(route, vehicle, Settings(finish="stop"))
    assert stop["feasible"]
    assert stop["summary"]["finish_speed_mps"] <= 0.8
    assert any(step["brake"] > 0 for step in stop["plan"])


def test_penalty_duration_magnitude_average_and_global_switch(vehicle):
    tracking = Tracking()
    tracking.add((5, 10, 20), 0, 10, 2)
    assert tracking.below_s == 1
    assert tracking.max_below_mps == 5
    assert tracking.below_integral == pytest.approx(0.25 / 3)
    tracking.add((5, 10, 20), 25, 25, 3)
    assert tracking.above_s == 3
    assert tracking.above_integral == pytest.approx(0.75)
    for speed in (9, 11):
        deviation = Tracking()
        deviation.add((5, 10, 20), speed, speed, 5)
        assert deviation.tracking_integral == pytest.approx(0.05)
    route = read_route("flat.json")
    route.time_goal_s = 30
    targeted = solve(route, vehicle, Settings(objective="economy"))
    disabled = solve(
        route,
        vehicle,
        Settings(objective="economy", use_route_targets=False),
    )
    assert targeted["feasible"] and disabled["feasible"]
    assert targeted["goal"]["difference_s"] > 0
    assert targeted["speed_tracking"]["below_s"] > 0
    assert targeted["summary"]["finish_speed_mps"] >= 30 / 3.6
    assert "goal" not in disabled and "speed_tracking" not in disabled


def test_objective_tradeoff_without_speed_targets(vehicle):
    route = read_route("hills.json")
    plans = {
        name: solve(route, vehicle, Settings(objective=name, use_route_targets=False))
        for name in ("economy", "balanced", "performance")
    }
    assert all(result["feasible"] for result in plans.values())
    economy, balanced, performance = (
        plans[key]["summary"] for key in ("economy", "balanced", "performance")
    )
    assert economy["fuel_l"] <= balanced["fuel_l"] <= performance["fuel_l"]
    assert (
        performance["travel_time_s"]
        <= balanced["travel_time_s"]
        <= economy["travel_time_s"]
    )


def test_optimizer_can_choose_clutch_coasting(vehicle):
    route = read_route("downhill.json")
    settings = Settings(objective="economy", use_route_targets=False)
    result = solve(route, vehicle, settings)
    assert result["feasible"]
    open_clutch = [step for step in result["plan"] if not step["clutch"]]
    assert open_clutch and all(step["throttle"] == 0 for step in open_clutch)
    assert all(step["fuel_kg_s"] > 0 for step in open_clutch)
    assert any(step["brake"] > 0 for step in open_clutch)


@pytest.mark.parametrize(
    "budget, method, path",
    [
        (12, "SciPy shortest path", [2, 1]),
        (6, "SCIP", [3, 0]),
        (3, "SciPy shortest path", None),
    ],
)
def test_solver_adapter_returns_ordered_route_edges(budget, method, path):
    problem = PathProblem(
        source=0,
        sink=3,
        tails=np.array([2, 1, 0, 0]),
        heads=np.array([3, 3, 1, 2]),
        costs=np.array([2.0, 1.0, 1.0, 2.0]),
        time_s=np.array([2.0, 5.0, 5.0, 2.0]),
        fuel_kg=np.array([1.0, 1.0, 1.0, 1.0]),
        max_time_s=budget,
        max_fuel_kg=2,
    )
    solution = solve_path(problem)
    assert solution.method == method
    if path is None:
        assert solution.status == "infeasible" and solution.path is None
    else:
        assert solution.status == "optimal"
        assert solution.path.tolist() == path
        assert solution.objective == solution.best_bound == sum(problem.costs[path])


def test_solver_adapter_preserves_coupled_lateness_cost():
    problem = PathProblem(
        source=0,
        sink=4,
        tails=np.array([0, 0, 0, 1, 2, 3]),
        heads=np.array([1, 2, 3, 4, 4, 4]),
        costs=np.array([0.0, 3.5, 7.0, 0.0, 0.0, 0.0]),
        time_s=np.array([10.0, 7.0, 4.0, 0.0, 0.0, 0.0]),
        fuel_kg=np.zeros(6),
        max_time_s=12,
        max_fuel_kg=1,
        time_penalty=(np.array([0.0, 1.0, 3.0]), np.array([0.0, -5.0, -20.0])),
    )
    solution = solve_path(problem)
    assert solution.method == "SCIP" and solution.status == "optimal"
    assert solution.path.tolist() == [1, 4]
    assert solution.objective == solution.best_bound == 5.5
