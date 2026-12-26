"""Whole plans on short routes."""

import pytest
from routes import flat_route, light, make_route, stop_sign

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.planning.route_model import CORNER_GRIP_LIMIT
from motor_lab.planning.solve import solve
from motor_lab.settings import Settings
from motor_lab.storage import read_route
from motor_lab.vehicles import Motorcycle


def test_launch_converges_and_objective_selects_its_intensity(bike):
    route = make_route(
        1000,
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": 0,
                "reference_speed_mps": 50 / 3.6,
                "max_speed_mps": 14,
            },
            {"distance_m": 100, "min_speed_mps": 13.6},
        ],
    )
    choices = []
    for objective in ("economy", "balanced", "performance"):
        measurements = []
        for step in (1, 0.5):
            result = solve(
                route,
                bike,
                Settings(
                    objective=objective,
                    step_min_m=step,
                    reference_weight=0.1,
                    finish="rolling",
                    initial_fuel_l=4,
                    clutch_penalty_ml=0,
                    # Isolate the objective's effect from the lugging zone,
                    # which lifts the gentlest launch above its ceiling.
                    lug_ceiling_fraction=0,
                ),
            )
            assert result["feasible"]
            early = [row for row in result["plan"] if row["end_distance_m"] <= 100]
            measurements.append(
                [sum(row[key] for row in early) for key in ("duration_s", "fuel_kg")]
            )
            assert any(shift["gear"] == 2 for shift in result["shifts"])
        assert measurements[0] == pytest.approx(measurements[1], rel=0.01)
        choices.append((*measurements[1], result["summary"]["launch_rpm"]))
    # Each objective buys a quicker first 100 m with more fuel. The launch RPM
    # comes from five choices, so two objectives may share one.
    times, fuels, rpms = zip(*choices)
    assert times[0] > times[1] > times[2]
    assert fuels[0] < fuels[1] < fuels[2]
    assert rpms[0] <= rpms[1] < rpms[2]


def test_default_grid_preserves_speed_resolution_on_15_km_route(bike):
    route = make_route(15000)
    result = solve(route, bike, Settings())
    assert result["feasible"]
    assert result["solver"]["speed_step_mps"] == 0.5


def test_a_creeping_start_can_use_clutch_slip(bike):
    result = solve(flat_route(), bike, Settings(start_speed_mps=0.5))
    assert result["feasible"] and result["summary"]["launch_rpm"] is not None
    assert result["rpm_trace"][0]["speed_mps"] == 0.5


@pytest.mark.parametrize("fixture", ["flat", "hills", "uphill", "downhill"])
def test_solver_persists_selected_transitions(fixture, bike):
    route, settings = read_route(f"{fixture}.json"), Settings()
    solution = solve(route, bike, settings)
    assert solution["feasible"]
    assert solution["solver"]["objective"] < solution["solver"]["grid_objective"]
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
    assert settings.finish == "stop" and summary["finish_speed_mps"] <= 0.8
    assert any(step["brake"] > 0 for step in plan)
    assert summary["fuel_kg"] == pytest.approx(sum(step["fuel_kg"] for step in plan))
    assert summary["travel_time_s"] == pytest.approx(
        sum(step["duration_s"] for step in plan)
    )
    assert summary["fuel_l"] == pytest.approx(
        summary["fuel_kg"] / bike.fuel.density_kg_l
    )
    assert abs(summary["energy_residual_j"]) < 1e-6
    for left, right in zip(plan, plan[1:]):
        assert left["end_speed_mps"] == right["start_speed_mps"]
        assert left["end_distance_m"] == right["start_distance_m"]
        assert 0 <= left["brake"] <= 1 + 1e-9
        assert 0 <= left["load"] <= 1
    assert telemetry[-1]["fuel_kg"] == summary["fuel_kg"]
    gears = [telemetry[0]["gear"], *(shift["gear"] for shift in solution["shifts"])]
    assert all(abs(a - b) == 1 for a, b in zip(gears, gears[1:]))
    if fixture == "flat":
        launch_rpm = plan[0]["launch_rpm"]
        trace = solution["rpm_trace"]
        rev, slip = trace[:2]
        assert rev["rpm"] == bike.engine.idle_rpm and rev["distance_m"] == 0
        assert slip["rpm"] == launch_rpm and slip["distance_m"] == 0
        assert not slip["clutch"]
        first_locked = next(point for point in trace if point["clutch"])
        assert first_locked["rpm"] == pytest.approx(launch_rpm)
        assert all(
            row["duration_s"] <= 1.5 for row in plan if row["start_distance_m"] < 20
        )


def test_fuel_is_optional_and_defaults_to_a_full_tank(bike):
    settings = Settings()
    assert settings.initial_fuel_l == 10
    assert settings.clutch_penalty_ml == 0.1
    assert settings.fuel_in_tank_l(bike) == bike.chassis.tank_l
    empty = Settings(initial_fuel_l=None)
    route = flat_route()
    model = ManualModel(route, bike, empty, estimate_curve(bike.engine))
    assert model.initial_fuel == float("inf")
    assert model.mass == bike.mass_kg(0, empty.payload_kg)
    result = solve(route, bike, empty)
    assert result["feasible"] and result["summary"]["fuel_l"] > 0


def test_curve_reduces_longitudinal_grip_in_the_solved_plan(bike):
    route = make_route(
        1000,
        points=[
            {"distance_m": 450, "curvature_per_m": 0},
            {"distance_m": 480, "curvature_per_m": 0.08},
            {"distance_m": 530, "curvature_per_m": 0.08},
            {"distance_m": 560, "curvature_per_m": 0},
        ],
    )
    settings = Settings(objective="performance", finish="rolling")
    result = solve(route, bike, settings)
    assert result["feasible"]
    corners = [row for row in result["plan"] if row["lateral_accel_mps2"] > 0]
    assert (
        corners
        and max(row["combined_grip_fraction"] for row in corners)
        <= CORNER_GRIP_LIMIT + 1e-8
    )
    # The plan brakes for the corner on the approach or inside it.
    assert any(
        row["brake_force_n"] > 0
        for row in result["plan"]
        if 350 <= row["start_distance_m"] < 560
    )
    assert abs(result["summary"]["energy_residual_j"]) < 1e-6


def test_stop_sign_requires_a_stop_and_charges_wait(bike):
    route = make_route(1000, events=[stop_sign(500, wait_s=8)])
    result = solve(
        route,
        bike,
        Settings(use_speed_targets=False, finish="rolling"),
    )
    assert result["feasible"]
    inbound = next(row for row in result["plan"] if row["end_distance_m"] == 500)
    outbound = next(row for row in result["plan"] if row["start_distance_m"] == 500)
    assert inbound["end_speed_mps"] == pytest.approx(0.35)
    assert outbound["event_wait_s"] == 8
    assert outbound["duration_s"] >= outbound["motion_duration_s"] + 8
    assert result["summary"]["travel_time_s"] == pytest.approx(
        sum(row["duration_s"] for row in result["plan"])
    )
    wait_trace = [
        sample for sample in result["telemetry"] if sample["distance_m"] == 500
    ]
    assert any(
        sample["speed_mps"] == 0 and sample["fuel_kg_s"] > 0 for sample in wait_trace
    )
    stopped_vehicle = Motorcycle.model_validate(
        {
            **bike.model_dump(),
            "start_stop": {
                "enabled": True,
                "minimum_stop_s": 3,
                "restart_fuel_idle_s": 5,
            },
        }
    )
    model = ManualModel(
        route,
        stopped_vehicle,
        Settings(use_speed_targets=False, finish="rolling"),
        estimate_curve(stopped_vehicle.engine),
    )
    station = model.stations.index(500)
    assert 501 in model.stations
    stop_intervals = [
        right - left
        for left, right in zip(model.stations, model.stations[1:])
        if left >= 498 and right <= 502
    ]
    assert stop_intervals and max(stop_intervals) <= 2
    assert model.waits[station].engine_off
    assert model.waits[station].fuel_kg == pytest.approx(
        float(model.engine.idle_fuel(model.road["density"][station])) * 5
    )


def test_close_environment_sample_does_not_break_signal_relaunch(bike):
    # Reduced from the imported 18.9 km route. These elevation samples sat
    # beside a generated launch anchor and immediately before a second stop.
    route = make_route(
        300,
        points=[
            {"distance_m": 101, "elevation_m": 1.01},
            {"distance_m": 199.97, "elevation_m": 2.0},
        ],
        events=[
            stop_sign(100.081095),
            light(200, mode="closed"),
        ],
    )
    result = solve(route, bike, Settings(speed_step_mps=1))
    assert result["feasible"], result.get("reason")
    assert result["summary"]["event_stops"] == 2
    assert result["summary"]["event_wait_s"] == 28


def test_coarse_grid_relaunch_from_an_uphill_stop(bike):
    # Reduced from the uphill stop on the imported commute, with the launch
    # cells scaled to a 5/3 m/s speed grid and curvature samples inside them.
    route = make_route(
        300,
        defaults={"pressure_pa": 90500},
        points=[
            {"distance_m": 0, "elevation_m": 800},
            {"distance_m": 90, "curvature_per_m": 0.1179},
            {"distance_m": 99.45, "curvature_per_m": 0.0259},
            {
                "distance_m": 104.36,
                "curvature_per_m": 0.01668,
                "max_speed_mps": 25.0,
            },
            {
                "distance_m": 105.72,
                "curvature_per_m": 0.01317,
                "max_speed_mps": 25.0,
            },
            {"distance_m": 109.45, "curvature_per_m": 0},
            {"distance_m": 300, "elevation_m": 810.5},
        ],
        events=[stop_sign(100)],
    )
    settings = Settings(start_speed_mps=5, speed_step_mps=5 / 3)
    result = solve(route, bike, settings)
    assert result["feasible"], result.get("reason")
    assert abs(result["summary"]["energy_residual_j"]) < 1e-6


def test_probabilistic_signal_reports_expected_open_closed_mix(bike):
    route = make_route(
        500,
        events=[light(250, mode="probabilistic", probability_closed=0.25, wait_s=10)],
    )
    settings = Settings(
        use_speed_targets=False,
        finish="rolling",
        event_visibility_m=500,
        signal_state_limit=16,
    )
    result = solve(route, bike, settings)
    assert result["feasible"]
    scenarios = result["scenarios"]
    opened = scenarios["all_green"]["summary"]
    closed = scenarios["worst"]["summary"]
    expected = result["expected"]
    assert scenarios["all_green"]["feasible"]
    assert scenarios["worst"]["feasible"]
    assert expected["travel_time_s"] == pytest.approx(
        0.75 * opened["travel_time_s"] + 0.25 * closed["travel_time_s"]
    )
    assert expected["fuel_l"] == pytest.approx(
        0.75 * opened["fuel_l"] + 0.25 * closed["fuel_l"]
    )
    assert expected["score"] == pytest.approx(
        0.75 * scenarios["all_green"]["solver"]["objective"]
        + 0.25 * scenarios["worst"]["solver"]["objective"]
    )
    visible_100 = solve(
        route, bike, settings.model_copy(update={"event_visibility_m": 100})
    )
    visible_20 = solve(
        route, bike, settings.model_copy(update={"event_visibility_m": 20})
    )
    assert visible_100["feasible"] and visible_20["feasible"]
    assert expected["score"] <= visible_100["expected"]["score"] + 1e-9
    assert visible_100["expected"]["score"] <= visible_20["expected"]["score"] + 1e-9
    assert visible_100["expected"]["score"] <= max(
        scenarios[key]["solver"]["objective"] for key in ("all_green", "worst")
    )


def test_unreachable_stop_names_the_interval_and_nearby_event(bike):
    route = make_route(100, events=[stop_sign(2)])
    settings = Settings(start_speed_mps=20, speed_step_mps=1)
    result = solve(route, bike, settings)
    assert not result["feasible"]
    assert "Station 2.00 m" in result["reason"]
    assert "2.000 m interval" in result["reason"]
    assert "stop sign at 2.00 m" in result["reason"]
    assert "brake" in result["reason"]


def test_overlapping_signal_windows_share_approach_and_average_four_outcomes(bike):
    route = make_route(
        400,
        events=[
            light(225, probability_closed=0.25),
            light(280, probability_closed=0.75),
        ],
    )
    result = solve(
        route,
        bike,
        Settings(speed_step_mps=1, signal_state_limit=16, signal_draws=4000),
    )
    assert result["feasible"], result.get("reason")
    for field, mean in result["signal_spread"]["mean"].items():
        assert result["expected"][field] == pytest.approx(mean, rel=0.02)
    scenarios = result["scenarios"]

    def prefix(name, reveal):
        return [
            row for row in scenarios[name]["plan"] if row["end_distance_m"] <= reveal
        ]

    assert prefix("all_green", 125) == prefix("worst", 125)
    assert scenarios["worst"]["summary"]["event_stops"] == 2
    assert scenarios["worst"]["summary"]["event_wait_s"] == 50
    for scenario in scenarios.values():
        assert abs(scenario["summary"]["energy_residual_j"]) < 1e-6


def test_long_routes_coarsen_the_grid(bike, monkeypatch):
    from motor_lab.planning import route_model

    monkeypatch.setattr(route_model, "MAX_TRANSITIONS", 150_000)
    route = make_route(1000, time_goal_s=90)
    result = solve(
        route,
        bike,
        Settings(
            objective="economy",
            use_speed_targets=False,
            start_speed_mps=40 / 3.6,
            finish="start_speed",
        ),
    )
    assert result["feasible"]
    assert result["solver"]["speed_step_mps"] > 0.5
    assert "coarser" in result["solver"]["detail"]
