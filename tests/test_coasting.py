"""Steady trips at a matched average speed: pulse and glide, coasting and fuel cut."""

from functools import cache

import pytest
from routes import make_route

from motor_lab.physics.driveline import rpm_per_mps
from motor_lab.physics.engine import EngineModel
from motor_lab.physics.forces import road_loads
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.solve import solve
from motor_lab.road import LocalRoad
from motor_lab.settings import Settings
from motor_lab.storage import read_route
from motor_lab.units import RPM_TO_RAD_S


@pytest.fixture(scope="module")
def matched(bike):
    """Plans over 1.5 flat km at a given average speed, each solved once."""

    @cache
    def plan(kmh: float, **extra: float) -> dict:
        route = make_route(1500, time_goal_s=1500 / (kmh / 3.6))
        settings = Settings(
            objective="economy",
            use_speed_targets=False,
            start_speed_mps=kmh / 3.6,
            finish="start_speed",
            **{"clutch_penalty_ml": 0, "initial_fuel_l": 4, **extra},
        )
        return solve(route, bike, settings)

    return plan


def test_arrival_target_start_speed_finish_and_glides(matched):
    result = matched(40)
    summary = result["summary"]
    assert result["feasible"] and result["solver"]["status"] in ("optimal", "feasible")
    # The target is soft: the plan lands within a few percent of it.
    target = 1500 / (40 / 3.6)
    assert result["goal"]["target_s"] == pytest.approx(target)
    assert 0.97 * target <= summary["travel_time_s"] <= 1.05 * target
    assert summary["finish_speed_mps"] >= 40 / 3.6 - 1e-9
    assert result["solver"]["objective"] < result["solver"]["grid_objective"]
    assert abs(summary["energy_residual_j"]) < 1e-6
    plan = result["plan"]
    # Multi-interval glides follow the natural deceleration without braking.
    glide = [step for step in plan if not step["clutch"] and step["brake"] < 1e-6]
    assert len(glide) > 5
    assert summary["unlocked_time_s"] > 0.3 * summary["travel_time_s"]
    for left, right in zip(plan, plan[1:]):
        assert left["end_speed_mps"] == pytest.approx(right["start_speed_mps"])


def test_pulse_and_glide_beats_steady_cruise_at_low_speed(bike, matched):
    result = matched(40)
    curve = estimate_curve(bike.engine)
    engine = EngineModel(bike.engine, curve, bike.fuel)
    speed = 40 / 3.6
    mass = bike.mass_kg(4 * bike.fuel.density_kg_l, 80)
    loads = road_loads(LocalRoad(0, 293.15, 0, None, 0, None), bike, speed, mass)
    ratio = rpm_per_mps(bike)[-1]
    torque = (
        (loads.aero_n + loads.rolling_n + loads.grade_n)
        * bike.chassis.wheel_radius_m
        / (ratio * speed * RPM_TO_RAD_S * bike.chassis.wheel_radius_m)
        * speed
        / bike.drivetrain.efficiency
    )
    _, _, flow = engine.operate(speed * ratio, torque, loads.density)
    steady_l = float(flow) * 1500 / speed / bike.fuel.density_kg_l
    assert result["summary"]["fuel_l"] < 0.95 * steady_l


def test_clutch_cycle_penalty_trades_fuel_for_fewer_cycles(matched):
    free = matched(40)
    penalized = matched(40, clutch_penalty_ml=0.2)
    steady = matched(40, clutch_penalty_ml=5)
    cycles = [r["summary"]["clutch_engagements"] for r in (free, penalized, steady)]
    assert cycles[0] > cycles[1] > cycles[2] == 0
    fuel = [r["summary"]["fuel_l"] for r in (free, penalized, steady)]
    assert fuel[0] < fuel[2] and fuel[1] < fuel[2]


def test_default_speed_grid_matches_a_finer_grid(matched):
    """Guards the discretization: halving the speed step must barely move the score."""
    default = matched(45)
    finer = matched(45, speed_step_mps=0.25)
    # The soft arrival target lets a finer grid trade a little time for fuel, so
    # compare the optimal score (fuel plus lateness), not fuel alone.
    ratio = default["solver"]["objective"] / finer["solver"]["objective"]
    assert 0.99 < ratio < 1.01


def test_optimizer_can_choose_clutch_coasting(bike):
    route = read_route("downhill.json")
    settings = Settings(objective="economy", use_speed_targets=False)
    result = solve(route, bike, settings)
    assert result["feasible"]
    open_clutch = [step for step in result["plan"] if not step["clutch"]]
    assert open_clutch and all(step["load"] == 0 for step in open_clutch)
    assert all(step["fuel_kg_s"] > 0 for step in open_clutch)
    assert any(step["brake"] > 0 for step in open_clutch)


def test_fuel_cut_lets_injection_coast_in_gear_downhill(bike, injected_bike):
    route = make_route(
        2000,
        defaults={"elevation_m": 800},
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": 8,
                "reference_speed_mps": 12,
                "max_speed_mps": 50 / 3.6,
            },
            {"distance_m": 2000, "elevation_m": 640},
        ],
    )
    settings = Settings(
        objective="economy", start_speed_mps=40 / 3.6, above_weight=5000
    )
    carb = solve(route, bike, settings)
    efi = solve(route, injected_bike, settings)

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
