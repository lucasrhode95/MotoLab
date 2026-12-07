from math import pi

import numpy as np
import pytest

from motolab.domain import (
    RPM_TO_RAD_S,
    Draft,
    FuelInjection,
    LocalRoad,
    Motorcycle,
    Route,
    RouteLookup,
    Settings,
)
from motolab.optimizer import (
    CORNER_GRIP_LIMIT,
    SHIFT_COST_S,
    RouteModel,
    Tracking,
    solve,
)
from motolab.physics import (
    AIR_REFERENCE,
    EngineModel,
    G,
    drive_limits,
    estimate_curve,
    road_loads,
    rpm_per_mps,
)
from motolab.solver_adapter import PathProblem, solve_path
from motolab.storage import BUILTIN, Store, read_route, read_vehicle

# The flat route carries no speed targets; these tests use the 30/50/70 km/h band.
FLAT_BAND = {
    "distance_m": 0,
    "min_speed_mps": 30 / 3.6,
    "reference_speed_mps": 50 / 3.6,
    "max_speed_mps": 70 / 3.6,
}


def flat_route():
    data = read_route("flat.json").model_dump(exclude_none=True)
    return Route.model_validate({**data, "points": [FLAT_BAND]})


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def test_route_lookup_and_terminal_speed_band():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Uneven",
            "length_m": 1000,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 3,
                    "reference_speed_mps": 10,
                    "max_speed_mps": 20,
                },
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
        ({"length_m": 0}, "greater than"),
        ({"points": [{"distance_m": 10, "elevation_m": 20}]}, "Elevation change"),
        ({"points": [{"distance_m": 1010}]}, "distances must increase"),
        (
            {"points": [FLAT_BAND, {"distance_m": 400, "min_speed_mps": 30}]},
            "must not exceed the maximum at 400",
        ),
        (
            {"points": [{"distance_m": 500, "pressure_pa": 93000}]},
            "needs both endpoints",
        ),
        (
            {"points": [{"distance_m": 0, "max_speed_off": "after"}]},
            "needs a max_speed_mps value",
        ),
    ],
)
def test_invalid_routes(patch, message):
    data = flat_route().model_dump(exclude_none=True)
    with pytest.raises(ValueError, match=message):
        Route.model_validate({**data, **patch})


def test_adaptive_grid_preserves_route_points_and_resolves_launch(vehicle):
    route = Route.model_validate(
        {
            **flat_route().model_dump(exclude_none=True),
            "length_m": 1013,
            "points": [
                {"distance_m": 12.5, "elevation_m": 0.5},
                {"distance_m": 30, "headwind_mps": 2},
                {"distance_m": 1010, "temperature_k": 297},
            ],
        }
    )
    model = RouteModel(route, vehicle, Settings(), estimate_curve(vehicle.engine))
    assert set(model.route.knots) <= set(model.stations)
    assert model.stations[1] == 1.0
    assert max(b - a for a, b in zip(model.stations, model.stations[1:])) <= 100
    assert any(b - a >= 18 for a, b in zip(model.stations, model.stations[1:]))
    with pytest.raises(ValueError, match="minimum distance step"):
        Settings(step_min_m=5, step_max_m=4)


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
            "samples": [{"rpm": 1800, "torque_nm": 5}, {"rpm": 9500, "torque_nm": 7}],
        }
    )
    assert estimate_curve(sample_only).at(5650) == 6
    assert vehicle.mass_kg(8.1 * vehicle.fuel.density_kg_l, 80) == 208
    dry = Motorcycle.model_validate(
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


def test_road_loads_and_gearing(vehicle):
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


def injected(vehicle):
    return vehicle.model_copy(
        update={
            "engine": vehicle.engine.model_copy(update={"fuel_system": FuelInjection()})
        }
    )


def test_engine_core_and_fuel_systems(vehicle):
    curve = estimate_curve(vehicle.engine)
    carb = EngineModel(vehicle.engine, curve, vehicle.fuel)
    efi = EngineModel(injected(vehicle).engine, curve, vehicle.fuel)
    # Full load reproduces the catalog curve at reference air.
    for rpm in (3000, 6000, 8000):
        assert carb.limits(rpm, AIR_REFERENCE)[1] == pytest.approx(curve.at(rpm))
    # Warm idle burns roughly 0.1 L/h, from friction, pumping and efficiency.
    idle_l_h = carb.idle_flow_ref * 3600 / vehicle.fuel.density_kg_l
    assert 0.05 < idle_l_h < 0.25
    assert efi.idle_flow_ref < carb.idle_flow_ref
    # A choked closed throttle passes the idle air mass at any speed.
    for rpm in (3000, 6000, 9000):
        torque, load, fuel = carb.operate(rpm, -100.0, AIR_REFERENCE)
        assert torque < 0 and load == 0
        assert fuel == pytest.approx(carb.idle_flow_ref)
        cut_torque, _, cut_fuel = efi.operate(rpm, -100.0, AIR_REFERENCE)
        assert cut_fuel == 0 and cut_torque < torque
    # Below the cut-off speed, injection keeps the closed throttle fired.
    assert efi.operate(1800, -100.0, AIR_REFERENCE)[2] > 0
    # Fuel rises with load, and the most efficient load is below full load.
    closed, full = carb.limits(5000, AIR_REFERENCE)
    torques = closed + np.linspace(0.05, 1, 20) * (full - closed)
    _, loads, fuel = carb.operate(5000, torques, AIR_REFERENCE)
    assert np.all(np.diff(fuel) > 0) and np.all(np.diff(loads) > 0)
    bsfc = np.where(torques > 0, fuel / (torques * 5000 * RPM_TO_RAD_S), np.inf)
    assert 0.6 < loads[np.argmin(bsfc)] < 1
    # Thin air: torque falls with density, and fixed jets richen the mixture.
    thin = 0.85 * AIR_REFERENCE
    for model, richer in ((carb, True), (efi, False)):
        _, _, sea = model.operate(6000, 1e9, AIR_REFERENCE)
        sea_torque = model.limits(6000, AIR_REFERENCE)[1]
        _, _, high = model.operate(6000, 1e9, thin)
        high_torque = model.limits(6000, thin)[1]
        assert high_torque < 0.9 * sea_torque
        per_torque = (high / high_torque) / (sea / sea_torque)
        assert bool(per_torque > 1.05) == richer


def test_clutch_engagement_energy(vehicle):
    route = flat_route()
    model = RouteModel(route, vehicle, Settings(), estimate_curve(vehicle.engine))
    speed = np.array([12.0])
    delay, work, heat, sync = model.engagement(5, speed, None)
    omega = speed * model.rpm_factors[4] * RPM_TO_RAD_S
    idle = vehicle.engine.idle_rpm * RPM_TO_RAD_S
    kinetic = 0.5 * vehicle.engine.crank_inertia_kg_m2 * (omega**2 - idle**2)
    assert work == pytest.approx(heat + kinetic)
    assert delay == sync
    # After an upshift the crank starts nearer the gearbox speed than idle.
    _, upshift, _, _ = model.engagement(5, speed, 4)
    assert abs(upshift) < work
    assert model.inertial_mass == pytest.approx(
        model.mass
        + vehicle.chassis.wheel_inertia_kg_m2 / vehicle.chassis.wheel_radius_m**2
    )


def test_launch_traction_wheelie_and_clutch_capacity(vehicle):
    chassis = vehicle.chassis
    mass = 207
    normal = mass * G
    traction, front = drive_limits(chassis, normal, 0, mass, 0)
    assert traction == pytest.approx(
        chassis.grip_coefficient * normal * chassis.rear_share
    )
    assert front == pytest.approx(normal * (1 - chassis.rear_share))
    wheelie_accel = (
        G * (1 - chassis.rear_share) * chassis.wheelbase_m / chassis.cg_height_m
    )
    assert drive_limits(chassis, normal, 0, mass, wheelie_accel)[1] == pytest.approx(0)
    assert drive_limits(chassis, normal, 0, mass, wheelie_accel + 1)[1] < 0

    route = flat_route()
    curve = estimate_curve(vehicle.engine)
    baseline = RouteModel(route, vehicle, Settings(), curve)

    def accepts(model, speed):
        option = model.gear_count + len(model.launch_rpms)
        landing = option if speed * model.rpm_factors[0] < model.launch_rpms[-1] else 1
        return model.replay(0, 0, speed, option, landing) is not None

    assert accepts(baseline, 3.0)
    for limited in (
        vehicle.model_copy(
            update={
                "drivetrain": vehicle.drivetrain.model_copy(
                    update={"clutch_capacity_nm": 4}
                )
            }
        ),
        vehicle.model_copy(
            update={"chassis": chassis.model_copy(update={"grip_coefficient": 0.15})}
        ),
        vehicle.model_copy(
            update={
                "chassis": chassis.model_copy(
                    update={"rear_share": 0.8, "cg_height_m": 0.9}
                )
            }
        ),
    ):
        assert not accepts(RouteModel(route, limited, Settings(), curve), 3.0)


def test_declutched_gear_clicks_require_time_and_add_cost(vehicle):
    route = flat_route()
    model = RouteModel(
        route,
        vehicle,
        Settings(step_min_m=25, step_max_m=25),
        estimate_curve(vehicle.engine),
    )
    staying = model.replay(0, 9.0, 8.0, 1, -1)
    shifting = model.replay(0, 9.0, 8.0, 1, -5)
    assert shifting[0][5:7] == staying[0][5:7]
    assert shifting[1] - staying[1] == pytest.approx(
        4 * SHIFT_COST_S / model.time_scale
    )
    assert model.replay(0, 30.0, 27.0, -1, -2) is not None
    assert model.replay(0, 30.0, 27.0, -1, -5) is None
    assert model.replay(0, 8.0, 7.0, -1, 5) is None


def test_glides_split_by_start_station_match_one_pass(vehicle):
    model = RouteModel(
        flat_route(), vehicle, Settings(), estimate_curve(vehicle.engine)
    )
    whole = model.all_glides()
    middle = len(model.segments) // 3
    head, tail = model.all_glides(0, middle), model.all_glides(middle)
    for name in ("tails", "heads", "costs", "span"):
        assert np.array_equal(
            getattr(whole, name),
            np.concatenate([getattr(head, name), getattr(tail, name)]),
        )


def test_oversized_grid_fails_before_the_full_glide_pass(vehicle, monkeypatch):
    from motolab import optimizer

    model = RouteModel(
        flat_route(), vehicle, Settings(), estimate_curve(vehicle.engine)
    )
    monkeypatch.setattr(optimizer, "MAX_TRANSITIONS", 1)
    stages = []
    with pytest.raises(optimizer.GridTooLarge):
        model.build(lambda stage, done, total: stages.append(stage))
    # Only the cheap probe ran; the slow glide stage never started.
    assert "glides" not in stages


def test_shift_can_finish_across_short_control_intervals(vehicle):
    model = RouteModel(
        flat_route(), vehicle, Settings(), estimate_curve(vehicle.engine)
    )
    edges = model.all_glides()
    indices = np.flatnonzero(edges.span < 0)
    assert len(indices)
    for index in indices:
        start, tail = divmod(int(edges.tails[index]), model.layer_size)
        prior, speed = divmod(tail - model.physical_nodes, model.speed_count)
        v1, gear = model.decode(edges.heads[index])
        if prior + 1 != gear:
            break
    else:
        pytest.fail("Expected an adjacent gear change to span multiple intervals")
    span = -int(edges.span[index])
    rows = list(
        model.expand_shift(
            start, span, model.speeds[speed], v1, prior + 1, gear, edges.costs[index]
        )
    )
    assert len(rows) >= 2
    clicks = [row[10].click_at_s for row in rows if row[10].click_at_s is not None]
    assert len(clicks) == 1
    assert rows[-1][10].locks_at_end and rows[-1][10].heat_j > 0
    assert sum(row[5] for row in rows) == pytest.approx(edges.time_s[index])
    assert rows[-1][9] < 0


def test_launch_converges_and_objective_selects_its_intensity(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Standing start",
            "length_m": 1000,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 0,
                    "reference_speed_mps": 50 / 3.6,
                    "max_speed_mps": 14,
                },
                {"distance_m": 100, "min_speed_mps": 13.6},
            ],
        }
    )
    choices = []
    for objective in ("economy", "balanced", "performance"):
        measurements = []
        for step in (1, 0.5):
            result = solve(
                route,
                vehicle,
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
        choices.append(
            (result["summary"]["launch_rpm"], result["plan"][1]["end_speed_mps"])
        )
    assert choices[0][0] < choices[1][0] < choices[2][0]
    assert choices[0][1] < choices[1][1] < choices[2][1]


def test_default_grid_preserves_speed_resolution_on_15_km_route(vehicle):
    route = Route.model_validate(
        {"schema_version": 1, "name": "Long flat", "length_m": 15000, "defaults": {}}
    )
    result = solve(route, vehicle, Settings())
    assert result["feasible"]
    assert result["solver"]["speed_step_mps"] == 0.5


def test_a_creeping_start_can_use_clutch_slip(vehicle):
    result = solve(flat_route(), vehicle, Settings(start_speed_mps=0.5))
    assert result["feasible"] and result["summary"]["launch_rpm"] is not None
    assert result["rpm_trace"][0]["speed_mps"] == 0.5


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
        assert 0 <= left["load"] <= 1
    assert telemetry[-1]["fuel_kg"] == summary["fuel_kg"]
    gears = [telemetry[0]["gear"], *(shift["gear"] for shift in solution["shifts"])]
    assert all(abs(a - b) == 1 for a, b in zip(gears, gears[1:]))
    if fixture == "flat":
        launch_rpm = plan[0]["launch_rpm"]
        trace = solution["rpm_trace"]
        rev, slip = trace[:2]
        assert rev["rpm"] == vehicle.engine.idle_rpm and rev["distance_m"] == 0
        assert slip["rpm"] == launch_rpm and slip["distance_m"] == 0
        assert not slip["clutch"]
        first_locked = next(point for point in trace if point["clutch"])
        assert first_locked["rpm"] == pytest.approx(launch_rpm)
        assert all(
            row["end_distance_m"] - row["start_distance_m"] <= 2
            for row in plan
            if row["start_distance_m"] < 20 and row["start_speed_mps"] < 5
        )


def test_fuel_is_optional_and_defaults_to_a_full_tank(vehicle):
    settings = Settings()
    assert settings.initial_fuel_l == 10
    assert settings.clutch_penalty_ml == 0.1
    assert settings.fuel_in_tank_l(vehicle) == vehicle.chassis.tank_l
    empty = Settings(initial_fuel_l=None)
    route = flat_route()
    model = RouteModel(route, vehicle, empty, estimate_curve(vehicle.engine))
    assert model.initial_fuel == float("inf")
    assert model.mass == vehicle.mass_kg(0, empty.payload_kg)
    result = solve(route, vehicle, empty)
    assert result["feasible"] and result["summary"]["fuel_l"] > 0


def test_solver_reaches_stopped_finish(vehicle):
    route = flat_route()
    assert Settings().finish == "stop"
    stop = solve(route, vehicle, Settings())
    assert stop["feasible"]
    assert stop["summary"]["finish_speed_mps"] <= 0.8
    assert any(step["brake"] > 0 for step in stop["plan"])


def test_curve_reduces_longitudinal_grip_in_the_solved_plan(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "points": [
                {"distance_m": 450, "curvature_per_m": 0},
                {"distance_m": 480, "curvature_per_m": 0.08},
                {"distance_m": 530, "curvature_per_m": 0.08},
                {"distance_m": 560, "curvature_per_m": 0},
            ],
        }
    )
    settings = Settings(
        objective="performance", finish="rolling", continuous_speeds="on"
    )
    result = solve(route, vehicle, settings)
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


def test_road_condition_points_and_override(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            # The first value also covers the start.
            "points": [
                {"distance_m": 200, "road_condition": "wet"},
                {"distance_m": 500, "road_condition": "dry"},
            ],
        }
    )
    settings = Settings(
        wet_grip_multiplier=0.6,
        brake_threshold=0.2,
        corner_threshold=0.35,
    )
    curve = estimate_curve(vehicle.engine)
    model = RouteModel(route, vehicle, settings, curve)
    station = model.stations.index(500)
    assert all(model.wet_road[:station]) and not any(model.wet_road[station:])
    assert model.road["grip"][0] == pytest.approx(0.6 * model.road["grip"][station])
    assert model.road["brake_capacity"][0] < model.road["brake_capacity"][station]
    assert (model.brake_threshold, model.corner_threshold) == (0.2, 0.35)
    corrected = Route.model_validate(
        {
            **route.model_dump(),
            "points": [
                *route.model_dump()["points"],
                {"distance_m": 701.5, "road_condition": "wet"},
                {"distance_m": 799.3, "road_condition": "dry"},
            ],
        }
    )
    adjusted = RouteModel(corrected, vehicle, settings, curve)
    start, end = (adjusted.stations.index(distance) for distance in (701.5, 799.3))
    assert all(adjusted.wet_road[start:end]) and not adjusted.wet_road[end]
    for condition, wet in (("dry", False), ("wet", True)):
        override = RouteModel(
            route.model_copy(update={"road_condition_override": condition}),
            vehicle,
            settings,
            curve,
        )
        assert set(override.wet_road) == {wet}


def test_a_wet_road_dries_linearly_with_rain_age(vehicle):
    def grip_scale(age, override=False):
        route = Route.model_validate(
            {
                "schema_version": 1,
                "length_m": 1000,
                **(
                    {"road_condition_override": "wet", "rain_age_override_hours": age}
                    if override
                    else {
                        "points": [
                            {
                                "distance_m": 0,
                                "road_condition": "wet",
                                "rain_age_hours": age,
                            }
                        ]
                    }
                ),
            }
        )
        settings = Settings(wet_grip_multiplier=0.6, drying_time_hours=2)
        model = RouteModel(route, vehicle, settings, estimate_curve(vehicle.engine))
        return model.road["grip_scale"][0]

    # A blank age is fully wet.
    assert grip_scale(None) == pytest.approx(0.6)
    assert grip_scale(1, override=True) == pytest.approx(0.8)
    assert grip_scale(1) == pytest.approx(0.8)
    assert grip_scale(3) == pytest.approx(1.0)


def test_rain_age_needs_a_wet_point():
    with pytest.raises(ValueError, match="needs a wet road_condition"):
        Route.model_validate(
            {
                "schema_version": 1,
                "length_m": 1000,
                "points": [
                    {"distance_m": 0, "road_condition": "dry", "rain_age_hours": 1}
                ],
            }
        )


@pytest.mark.parametrize(
    "objective,threshold",
    [("economy", 0.25), ("balanced", 0.30), ("performance", 0.50)],
)
def test_braking_cost_and_known_stop_approach(vehicle, objective, threshold):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 10,
                    "reference_speed_mps": 12,
                    "max_speed_mps": 15,
                }
            ],
            "events": [{"distance_m": 500, "kind": "stop_sign"}],
        }
    )
    model = RouteModel(
        route, vehicle, Settings(objective=objective), estimate_curve(vehicle.engine)
    )
    capacity = 1000
    assert model.brake_cost(threshold * capacity, capacity, 2) == 0
    excess = model.brake_cost((threshold + 0.1) * capacity, capacity, 2)
    assert excess > 0
    assert model.brake_cost((threshold + 0.2) * capacity, capacity, 2) == pytest.approx(
        4 * excess
    )
    index = model.stations.index(500)
    lower, target, upper = model.segments[index - 1][3]
    assert 0 < lower == target < 10
    assert upper == 15
    assert model.segments[index][3] == (10, 12, 15)
    assert model.road["brake_capacity"][index - 1] == pytest.approx(
        vehicle.chassis.brake_limit_mps2 * model.mass
    )


def test_stop_sign_requires_a_stop_and_charges_wait(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "events": [
                {"distance_m": 500, "kind": "stop_sign", "wait_s": 8, "source": "test"}
            ],
        }
    )
    result = solve(
        route,
        vehicle,
        Settings(use_speed_targets=False, finish="rolling", continuous_speeds="off"),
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
            **vehicle.model_dump(),
            "start_stop": {
                "enabled": True,
                "minimum_stop_s": 3,
                "restart_fuel_idle_s": 5,
            },
        }
    )
    model = RouteModel(
        route,
        stopped_vehicle,
        Settings(use_speed_targets=False, finish="rolling", continuous_speeds="off"),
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
    assert model.wait_engine_off[station]
    assert model.wait_fuel_at[station] == pytest.approx(
        float(model.engine.idle_fuel(model.road["density"][station])) * 5
    )


def test_close_environment_sample_does_not_break_signal_relaunch(vehicle):
    # Reduced from the imported 18.9 km route. These elevation samples sat
    # beside a generated launch anchor and immediately before a second stop.
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "points": [
                {"distance_m": 101, "elevation_m": 1.01},
                {"distance_m": 199.97, "elevation_m": 2.0},
            ],
            "events": [
                {"distance_m": 100.081095, "kind": "stop_sign"},
                {"distance_m": 200, "kind": "traffic_light", "mode": "closed"},
            ],
        }
    )
    result = solve(route, vehicle, Settings(speed_step_mps=1))
    assert result["feasible"], result.get("reason")
    assert result["summary"]["event_stops"] == 2
    assert result["summary"]["event_wait_s"] == 28


def test_coarse_grid_relaunch_can_hold_speed_with_clutch_slip(vehicle):
    # Reduced from the uphill stop on the imported commute. The launch cells
    # scale with this grid, so the relaunch climbs to 10/3 m/s; the 1.36 m
    # knot-to-knot cell cannot reach the next 5 m/s speed, so it holds that
    # speed in slip instead. A speed target keeps those knots exact inside the
    # launch cell, where a plain profile sample would be dropped.
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "defaults": {"pressure_pa": 90500},
            "points": [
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
            "events": [{"distance_m": 100, "kind": "stop_sign"}],
        }
    )
    settings = Settings(
        start_speed_mps=5, speed_step_mps=5 / 3, continuous_speeds="off"
    )
    result = solve(route, vehicle, settings)
    assert result["feasible"], result.get("reason")
    held = next(row for row in result["plan"] if row["end_distance_m"] == 105.72)
    assert held["start_speed_mps"] == held["end_speed_mps"] == pytest.approx(10 / 3)
    assert held["clutch_slip_s"] == pytest.approx(held["motion_duration_s"])
    assert held["clutch_slip_j"] > 0
    assert abs(result["summary"]["energy_residual_j"]) < 1e-6


def test_a_coarse_grid_drops_profile_samples_from_the_first_launch_cell(vehicle):
    # Reduced from a 35.6 km imported commute coarsened to 2 m/s. An elevation
    # sample 2.65 m past a light split the launch into 1 m and 1.65 m cells; a
    # slipping launch at 2 m/s could neither reach 4 m/s nor hold on the
    # downhill, so every red state at the light died. Speed knots stay exact.
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "points": [
                {"distance_m": 0, "elevation_m": 0},
                {"distance_m": 102.65, "elevation_m": -1.7},
                {"distance_m": 104.0, "max_speed_mps": 25.0},
                {"distance_m": 300, "elevation_m": -5.1},
            ],
            "events": [{"distance_m": 100, "kind": "stop_sign"}],
        }
    )

    def stations(step):
        settings = Settings(speed_step_mps=step, finish="rolling", start_speed_mps=8)
        return RouteModel(
            route, vehicle, settings, estimate_curve(vehicle.engine)
        ).stations

    coarse = stations(2.0)
    assert 102.65 not in coarse
    assert 104.0 in coarse
    # One coarse launch jump fits between the stop and the next station.
    assert min(s for s in coarse if s > 100) - 100 >= 1
    assert 102.65 in stations(0.5)


def test_open_signal_has_no_route_model_effect(vehicle):
    base = Route.model_validate({"schema_version": 1, "length_m": 500})
    opened = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 500,
            "events": [
                {
                    "distance_m": 250,
                    "kind": "traffic_light",
                    "mode": "open",
                    "wait_s": 30,
                }
            ],
        }
    )
    settings = Settings(continuous_speeds="off")
    baseline = RouteModel(base, vehicle, settings, estimate_curve(vehicle.engine))
    with_open_signal = RouteModel(
        opened, vehicle, settings, estimate_curve(vehicle.engine)
    )
    assert with_open_signal.stations == baseline.stations
    assert with_open_signal.route.knots == baseline.route.knots
    assert with_open_signal.stop_at == baseline.stop_at
    assert with_open_signal.wait_at == baseline.wait_at


def test_closed_signal_has_same_stop_and_wait_as_stop_sign(vehicle):
    stop = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 500,
            "events": [{"distance_m": 250, "kind": "stop_sign", "wait_s": 8}],
        }
    )
    signal = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 500,
            "events": [
                {
                    "distance_m": 250,
                    "kind": "traffic_light",
                    "mode": "closed",
                    "wait_s": 8,
                }
            ],
        }
    )
    settings = Settings(continuous_speeds="off")
    stop_model = RouteModel(stop, vehicle, settings, estimate_curve(vehicle.engine))
    signal_model = RouteModel(signal, vehicle, settings, estimate_curve(vehicle.engine))
    assert signal_model.stations == stop_model.stations
    assert signal_model.stop_at == stop_model.stop_at
    assert signal_model.wait_at == stop_model.wait_at


def test_probabilistic_signal_reports_expected_open_closed_mix(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 500,
            "events": [
                {
                    "distance_m": 250,
                    "kind": "traffic_light",
                    "mode": "probabilistic",
                    "probability_closed": 0.25,
                    "wait_s": 10,
                    "source": "test",
                }
            ],
        }
    )
    settings = Settings(
        use_speed_targets=False,
        finish="rolling",
        continuous_speeds="off",
        event_visibility_m=500,
        signal_state_limit=16,
    )
    result = solve(route, vehicle, settings)
    assert result["feasible"]
    scenarios = result["scenarios"]
    opened = scenarios["all_open"]["summary"]
    closed = scenarios["all_closed"]["summary"]
    expected = result["expected"]
    assert scenarios["all_open"]["feasible"]
    assert scenarios["all_closed"]["feasible"]
    assert expected["travel_time_s"] == pytest.approx(
        0.75 * opened["travel_time_s"] + 0.25 * closed["travel_time_s"]
    )
    assert expected["fuel_l"] == pytest.approx(
        0.75 * opened["fuel_l"] + 0.25 * closed["fuel_l"]
    )
    assert expected["score"] == pytest.approx(
        0.75 * scenarios["all_open"]["solver"]["objective"]
        + 0.25 * scenarios["all_closed"]["solver"]["objective"]
    )
    visible_100 = solve(
        route, vehicle, settings.model_copy(update={"event_visibility_m": 100})
    )
    visible_20 = solve(
        route, vehicle, settings.model_copy(update={"event_visibility_m": 20})
    )
    assert visible_100["feasible"] and visible_20["feasible"]
    assert expected["score"] <= visible_100["expected"]["score"] + 1e-9
    assert visible_100["expected"]["score"] <= visible_20["expected"]["score"] + 1e-9
    assert visible_100["expected"]["score"] <= max(
        scenarios[key]["solver"]["objective"] for key in ("all_open", "all_closed")
    )


def test_unreachable_stop_names_the_interval_and_nearby_event(vehicle, tmp_path):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 100,
            "events": [{"distance_m": 2, "kind": "stop_sign"}],
        }
    )
    settings = Settings(start_speed_mps=20, speed_step_mps=1)
    store = Store(tmp_path)
    project = store.create_project("Rolling stop")["id"]
    with pytest.raises(ValueError, match="stop at 2.00 m is too close"):
        store.save_draft(project, Draft(route=route, settings=settings))

    result = solve(route, vehicle, settings)
    assert not result["feasible"]
    assert "Station 2.00 m" in result["reason"]
    assert "2.000 m interval" in result["reason"]
    assert "stop sign at 2.00 m" in result["reason"]
    assert "brake" in result["reason"]


def test_overlapping_signal_windows_share_approach_and_average_four_outcomes(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 400,
            "events": [
                {
                    "distance_m": 225,
                    "kind": "traffic_light",
                    "probability_closed": 0.25,
                },
                {
                    "distance_m": 280,
                    "kind": "traffic_light",
                    "probability_closed": 0.75,
                },
            ],
        }
    )
    result = solve(route, vehicle, Settings(speed_step_mps=1, signal_state_limit=16))
    assert result["feasible"], result.get("reason")
    outcomes = result["signal_outcomes"]
    assert outcomes["method"] == "exact"
    expected_weights = {(): 0.1875, (225,): 0.0625, (280,): 0.5625, (225, 280): 0.1875}
    assert {
        tuple(outcome["closed_at_m"]): outcome["probability"]
        for outcome in outcomes["outcomes"]
    } == expected_weights
    for field in ("score", "travel_time_s", "fuel_kg"):
        assert result["expected"][field] == pytest.approx(
            sum(
                outcome["probability"] * outcome[field]
                for outcome in outcomes["outcomes"]
            )
        )
    scenarios = result["scenarios"]

    def prefix(name, reveal):
        return [
            row for row in scenarios[name]["plan"] if row["end_distance_m"] <= reveal
        ]

    assert prefix("all_open", 125) == prefix("all_closed", 125)
    assert prefix("all_open", 180) == prefix("most_likely", 180)
    assert scenarios["all_closed"]["summary"]["event_stops"] == 2
    assert scenarios["all_closed"]["summary"]["event_wait_s"] == 50
    for scenario in scenarios.values():
        assert abs(scenario["summary"]["energy_residual_j"]) < 1e-6


def test_average_speed_deadband_preserves_independent_speed_limits(vehicle):
    route = flat_route()
    curve = estimate_curve(vehicle.engine)
    model = RouteModel(route, vehicle, Settings(), curve)
    band = (5.0, 10.0, 20.0)
    speeds = np.array([8.0, 9.0, 10.0, 11.0, 12.0, 21.0])
    assert model.tracking_cost(speeds, speeds, 2, band) == pytest.approx(
        [0.1, 0, 0, 0, 0.1, 9.2]
    )
    assert model.tracking_cost(8.0, 12.0, 2, band) == pytest.approx(1 / 60)
    assert model.tracking_cost(11.0, 11.0, 2, (5, 10, 10.5)) == pytest.approx(0.275)
    assert model.tracking_cost(12.0, 12.0, 2, (0, 10, float("inf"))) == pytest.approx(
        0.1
    )
    exact = RouteModel(route, vehicle, Settings(reference_deadband=0), curve)
    assert exact.tracking_cost(9.0, 9.0, 2, band) == pytest.approx(0.1)


def test_penalty_duration_and_independent_time_goal(vehicle):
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
    route = flat_route()
    route.time_goal_s = 30
    targeted = solve(route, vehicle, Settings(objective="economy", finish="rolling"))
    disabled = solve(
        route,
        vehicle,
        Settings(objective="economy", use_speed_targets=False),
    )
    assert targeted["feasible"] and disabled["feasible"]
    assert targeted["goal"]["difference_s"] > 0
    assert targeted["speed_tracking"]["below_s"] > 0
    assert targeted["summary"]["finish_speed_mps"] >= 30 / 3.6
    assert disabled["goal"]["target_s"] == 30
    assert "speed_tracking" not in disabled


@pytest.fixture(scope="module")
def hills_plans(vehicle):
    """Solve the built-in hills route once per objective and arrival target."""
    route = read_route("hills.json")
    plans = {}

    def plan(objective, target_s=None):
        if (objective, target_s) not in plans:
            plans[objective, target_s] = solve(
                route.model_copy(update={"time_goal_s": target_s}),
                vehicle,
                Settings(objective=objective, use_speed_targets=False),
            )
        return plans[objective, target_s]

    return plan


def test_arrival_target_speeds_up_balanced_and_performance(hills_plans):
    free = hills_plans("balanced")
    assert "goal" not in free
    free_s = free["summary"]["travel_time_s"]
    tight = hills_plans("balanced", 0.8 * free_s)
    assert tight["goal"]["target_s"] == pytest.approx(0.8 * free_s)
    assert tight["summary"]["travel_time_s"] < 0.95 * free_s
    assert tight["summary"]["fuel_l"] > free["summary"]["fuel_l"]
    # A target the plan already meets changes nothing.
    assert hills_plans("balanced", 1.5 * free_s)["summary"][
        "travel_time_s"
    ] == pytest.approx(free_s, rel=1e-6)
    # Performance already pays for every second; lateness is extra on top.
    fast = hills_plans("performance")["summary"]["travel_time_s"]
    pushed = hills_plans("performance", 1)["summary"]["travel_time_s"]
    assert pushed < fast


def test_unreachable_arrival_target_stays_feasible_and_arrives_early(hills_plans):
    free = hills_plans("performance")["summary"]["travel_time_s"]
    times = []
    for objective in ("economy", "balanced", "performance"):
        result = hills_plans(objective, 1)
        assert result["feasible"], result.get("reason")
        assert result["goal"]["difference_s"] > 0
        times.append(result["summary"]["travel_time_s"])
    assert max(times) < free
    assert max(times) < 1.01 * min(times)


def test_arrival_target_prices_expected_time_with_signals(vehicle):
    route = {
        "schema_version": 1,
        "length_m": 500,
        "events": [
            {
                "distance_m": 250,
                "kind": "traffic_light",
                "mode": "probabilistic",
                "probability_closed": 0.5,
                "wait_s": 10,
                "source": "test",
            }
        ],
    }
    settings = Settings(
        objective="balanced",
        use_speed_targets=False,
        finish="rolling",
        continuous_speeds="off",
        event_visibility_m=500,
    )
    free = solve(Route.model_validate(route), vehicle, settings)
    tight = solve(Route.model_validate({**route, "time_goal_s": 5}), vehicle, settings)
    assert free["feasible"] and tight["feasible"], tight.get("reason")
    assert "goal" not in free["expected"]
    goal = tight["expected"]["goal"]
    assert goal["target_s"] == 5
    assert goal["difference_s"] == pytest.approx(tight["expected"]["travel_time_s"] - 5)
    assert tight["expected"]["travel_time_s"] <= free["expected"]["travel_time_s"]


def test_objective_tradeoff_without_speed_targets(vehicle):
    route = read_route("hills.json")
    plans = {
        name: solve(route, vehicle, Settings(objective=name, use_speed_targets=False))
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
    settings = Settings(objective="economy", use_speed_targets=False)
    result = solve(route, vehicle, settings)
    assert result["feasible"]
    open_clutch = [step for step in result["plan"] if not step["clutch"]]
    assert open_clutch and all(step["load"] == 0 for step in open_clutch)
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


def matched(vehicle, kmh, length=1500, **extra):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Flat",
            "length_m": length,
            "time_goal_s": length / (kmh / 3.6),
            "defaults": {},
        }
    )
    settings = Settings(
        objective="economy",
        use_speed_targets=False,
        start_speed_mps=kmh / 3.6,
        finish="start_speed",
        **{"clutch_penalty_ml": 0, "initial_fuel_l": 4, **extra},
    )
    return solve(route, vehicle, settings)


def test_arrival_target_start_speed_finish_and_glides(vehicle):
    result = matched(vehicle, 40)
    summary = result["summary"]
    assert result["feasible"] and result["solver"]["status"] in ("optimal", "feasible")
    # The target is soft: the plan lands within a few percent of it.
    target = 1500 / (40 / 3.6)
    assert result["goal"]["target_s"] == pytest.approx(target)
    assert 0.97 * target <= summary["travel_time_s"] <= 1.05 * target
    assert summary["finish_speed_mps"] >= 40 / 3.6 - 1e-9
    assert result["solver"]["best_bound"] <= result["solver"]["objective"]
    assert abs(summary["energy_residual_j"]) < 1e-6
    plan = result["plan"]
    # Multi-interval glides follow the natural deceleration without braking.
    glide = [step for step in plan if not step["clutch"] and step["brake"] < 1e-6]
    assert len(glide) > 5
    assert summary["declutched_time_s"] > 0.3 * summary["travel_time_s"]
    for left, right in zip(plan, plan[1:]):
        assert left["end_speed_mps"] == pytest.approx(right["start_speed_mps"])


def test_pulse_and_glide_beats_steady_cruise_at_low_speed(vehicle):
    result = matched(vehicle, 40)
    curve = estimate_curve(vehicle.engine)
    engine = EngineModel(vehicle.engine, curve, vehicle.fuel)
    speed = 40 / 3.6
    mass = vehicle.mass_kg(4 * vehicle.fuel.density_kg_l, 80)
    loads = road_loads(LocalRoad(0, 293.15, 0, None, 0, None), vehicle, speed, mass)
    ratio = rpm_per_mps(vehicle)[-1]
    torque = (
        loads.total
        * vehicle.chassis.wheel_radius_m
        / (ratio * speed * RPM_TO_RAD_S * vehicle.chassis.wheel_radius_m)
        * speed
        / vehicle.drivetrain.efficiency
    )
    _, _, flow = engine.operate(speed * ratio, torque, loads.density)
    steady_l = float(flow) * 1500 / speed / vehicle.fuel.density_kg_l
    assert result["summary"]["fuel_l"] < 0.95 * steady_l


def test_fuel_cut_lets_injection_coast_in_gear_downhill(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Capped descent",
            "length_m": 2000,
            "defaults": {"elevation_m": 800},
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 8,
                    "reference_speed_mps": 12,
                    "max_speed_mps": 50 / 3.6,
                },
                {"distance_m": 2000, "elevation_m": 640},
            ],
        }
    )
    settings = Settings(
        objective="economy", start_speed_mps=40 / 3.6, above_weight=5000
    )
    carb = solve(route, vehicle, settings)
    efi = solve(route, injected(vehicle), settings)

    def share(result, test):
        plan = result["plan"]
        return sum(s["duration_s"] for s in plan if test(s)) / sum(
            s["duration_s"] for s in plan
        )

    # A carburetor burns the idle charge whether it coasts in gear or declutched.
    assert all(step["fuel_kg_s"] > 0 for step in carb["plan"])
    # Injection cuts fuel on overrun and holds speed with engine braking.
    assert share(efi, lambda s: s["clutch"] and s["fuel_kg_s"] == 0) > 0.6
    assert efi["summary"]["fuel_l"] < 0.3 * carb["summary"]["fuel_l"]


def test_the_minimum_and_maximum_clamp_a_traffic_average_outside_them():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Jam then fast traffic",
            "length_m": 2000,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 30 / 3.6,
                    "reference_speed_mps": 15 / 3.6,
                    "max_speed_mps": 60 / 3.6,
                },
                {"distance_m": 1000, "reference_speed_mps": 75 / 3.6},
            ],
        }
    )
    lookup = RouteLookup(route)
    assert lookup.at(500).band == pytest.approx((30 / 3.6, 30 / 3.6, 60 / 3.6))
    assert lookup.at(1500).band == pytest.approx((30 / 3.6, 60 / 3.6, 60 / 3.6))


def test_default_speed_grid_matches_a_finer_grid(vehicle):
    """Guards the discretization: halving the speed step must barely move the optimal score."""
    default = matched(vehicle, 45, length=1500)
    finer = matched(vehicle, 45, length=1500, speed_step_mps=0.25)
    for result in (default, finer):
        solver = result["solver"]
        assert (solver["objective"] - solver["best_bound"]) / solver["objective"] < 0.02
    # The soft arrival target lets a finer grid trade a little time for fuel, so
    # compare the optimal score (fuel plus lateness), not fuel alone.
    ratio = default["solver"]["objective"] / finer["solver"]["objective"]
    assert 0.98 < ratio < 1.025


def test_clutch_cycle_penalty_trades_fuel_for_fewer_cycles(vehicle):
    free = matched(vehicle, 40)
    penalized = matched(vehicle, 40, clutch_penalty_ml=0.2)
    steady = matched(vehicle, 40, clutch_penalty_ml=5)
    cycles = [r["summary"]["clutch_engagements"] for r in (free, penalized, steady)]
    assert cycles[0] > cycles[1] > cycles[2] == 0
    fuel = [r["summary"]["fuel_l"] for r in (free, penalized, steady)]
    assert fuel[0] < fuel[2] and fuel[1] < fuel[2]


def test_continuous_speeds_refine_the_grid_plan(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Flat",
            "length_m": 1000,
            "time_goal_s": 90,
            "defaults": {},
        }
    )
    common = dict(
        objective="economy",
        use_speed_targets=False,
        start_speed_mps=40 / 3.6,
        finish="start_speed",
        speed_step_mps=1.0,
        initial_fuel_l=4,
        clutch_penalty_ml=0,
        step_min_m=25,
        step_max_m=25,
    )
    grid = solve(route, vehicle, Settings(continuous_speeds="off", **common))
    refined = solve(route, vehicle, Settings(continuous_speeds="on", **common))
    assert refined["solver"]["objective"] <= grid["solver"]["objective"]
    assert "GLOP" in refined["solver"]["name"]
    summary = refined["summary"]
    assert summary["travel_time_s"] <= 1.05 * 90
    assert summary["finish_speed_mps"] >= 40 / 3.6 - 1e-6
    assert abs(summary["energy_residual_j"]) < 1e-6

    # The refined plan keeps the grid plan's gear and clutch sequence.
    def sequence(result):
        return [(s["gear"], s["clutch"]) for s in result["plan"]]

    assert sequence(refined) == sequence(grid)


def test_long_routes_coarsen_the_grid_and_refine(vehicle, monkeypatch):
    import motolab.optimizer as optimizer

    monkeypatch.setattr(optimizer, "MAX_TRANSITIONS", 150_000)
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": "Flat",
            "length_m": 1000,
            "time_goal_s": 90,
            "defaults": {},
        }
    )
    result = solve(
        route,
        vehicle,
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
    assert "refinement" in result["solver"]


def test_engine_use_penalties(vehicle):
    route = Route.model_validate({"schema_version": 1, "length_m": 500})
    curve = estimate_curve(vehicle.engine)
    settings = Settings(high_rpm_threshold=0.8, lug_load_threshold=0.25)
    model = RouteModel(route, vehicle, settings, curve)
    engine = vehicle.engine
    assert engine.idle_rpm == 1800
    # No penalty below the threshold; rising penalty toward the redline.
    assert (
        model.rev_cost(0.79 * engine.redline_rpm, 0.79 * engine.redline_rpm, 1.0) == 0
    )
    near = model.rev_cost(0.9 * engine.redline_rpm, 0.9 * engine.redline_rpm, 1.0)
    at = model.rev_cost(engine.redline_rpm, engine.redline_rpm, 1.0)
    assert 0 < near < at
    # The carburetor's lugging zone ends a quarter of the way from idle to
    # peak-power RPM, with full weight at idle fading to zero at the ceiling.
    idle = engine.idle_rpm
    assert model.lug_ceiling == pytest.approx(idle + 0.25 * (8000 - idle))
    middle = (idle + model.lug_ceiling) / 2
    assert model.lug_cost(idle, 0.2, 1.0) == 0
    assert model.lug_cost(model.lug_ceiling, 1.0, 1.0) == 0
    low, mid = model.lug_cost(idle, 1.0, 1.0), model.lug_cost(middle, 1.0, 1.0)
    assert low == pytest.approx(4 * mid) and low > 0
    off = RouteModel(route, vehicle, Settings(lug_ceiling_fraction=0), curve)
    assert off.lug_cost(idle, 1.0, 1.0) == 0


def test_tip_in_hesitates_longer_at_low_rpm_and_for_carburetors(vehicle):
    route = Route.model_validate({"schema_version": 1, "length_m": 500})
    curve = estimate_curve(vehicle.engine)
    model = RouteModel(route, vehicle, Settings(), curve)
    low, low_fuel = model.tip_in(2000.0, 1.0, 1e-3, 10.0)
    high, high_fuel = model.tip_in(6000.0, 1.0, 1e-3, 10.0)
    assert low > high > 0 and low_fuel > high_fuel > 0
    assert model.tip_in(2000.0, 0.0, 1e-3, 10.0)[0] == 0
    # Full opening at 2000 RPM: 0.1 s + 10 cycles / (2000 / 120) = 0.7 s.
    assert low_fuel == pytest.approx(0.2 * 1e-3 * 0.7)
    injected = Motorcycle.model_validate(
        {
            **vehicle.model_dump(),
            "engine": {
                **vehicle.engine.model_dump(),
                "fuel_system": {"kind": "injection"},
            },
        }
    )
    efi = RouteModel(route, injected, Settings(), estimate_curve(injected.engine))
    assert efi.tip_in(2000.0, 1.0, 1e-3, 10.0)[0] < low
    assert efi.lug_ceiling < model.lug_ceiling
