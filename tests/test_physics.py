"""The engine, the clutch and the forces on the road."""

from math import pi

import numpy as np
import pytest
from routes import flat_route

from motor_lab.physics.driveline import rpm_per_mps
from motor_lab.physics.engine import AIR_REFERENCE, EngineModel
from motor_lab.physics.forces import G, road_loads
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.road import LocalRoad
from motor_lab.settings import Settings
from motor_lab.storage import read_vehicle
from motor_lab.units import RPM_TO_RAD_S
from motor_lab.vehicles import Motorcycle


def test_engine_anchors_samples_and_bookkeeping(bike):
    engine = bike.engine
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
    assert bike.mass_kg(8.1 * bike.fuel.density_kg_l, 80) == 208
    dry = Motorcycle.model_validate(
        {
            **bike.model_dump(),
            "chassis": {
                **bike.chassis.model_dump(),
                "mass_basis": "dry",
                "reference_fuel_l": 0,
                "operating_fluids_kg": 1,
            },
        }
    )
    assert dry.mass_kg(3, 50) == 182
    assert read_vehicle(dry.model_dump_json()) == dry


def test_engine_core_and_fuel_systems(bike, injected_bike):
    curve = estimate_curve(bike.engine)
    carb = EngineModel(bike.engine, curve, bike.fuel)
    efi = EngineModel(injected_bike.engine, curve, bike.fuel)
    # Full load reproduces the catalog curve at reference air.
    for rpm in (3000, 6000, 8000):
        assert carb.limits(rpm, AIR_REFERENCE)[1] == pytest.approx(curve.at(rpm))
    # Warm idle burns roughly 0.1 L/h, from friction, pumping and efficiency.
    idle_l_h = carb.idle_fuel(AIR_REFERENCE) * 3600 / bike.fuel.density_kg_l
    assert 0.05 < idle_l_h < 0.25
    assert efi.idle_fuel(AIR_REFERENCE) < carb.idle_fuel(AIR_REFERENCE)
    # A choked closed throttle passes the idle air mass at any speed.
    for rpm in (3000, 6000, 9000):
        torque, load, fuel = carb.operate(rpm, -100.0, AIR_REFERENCE)
        assert torque < 0 and load == 0
        assert fuel == pytest.approx(carb.idle_fuel(AIR_REFERENCE))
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


def test_road_loads_and_gearing(bike):
    flat = road_loads(LocalRoad(0, 288.15, 0, None, 0, None), bike, 10, 200)
    up = road_loads(LocalRoad(1000, 288.15, 4, 101325, 0.1, None), bike, 10, 200)
    down = road_loads(LocalRoad(1000, 288.15, -20, None, -0.1, None), bike, 10, 200)
    assert flat.density == AIR_REFERENCE
    assert up.aero_n > flat.aero_n > down.aero_n
    assert up.grade_n == pytest.approx(200 * G * 0.1)
    assert down.grade_n == -up.grade_n and down.aero_n < 0
    assert down.density < flat.density
    expected = 60 * 3.333 * 3.000 * 3.083 / (2 * pi * bike.chassis.wheel_radius_m)
    assert rpm_per_mps(bike)[0] == pytest.approx(expected)


def test_clutch_engagement_energy(bike):
    route = flat_route()
    model = ManualModel(route, bike, Settings(), estimate_curve(bike.engine))
    speed = np.array([12.0])
    delay, work, heat, sync = model.engagement(5, speed, None)
    omega = speed * model.rpm_factors[4] * RPM_TO_RAD_S
    idle = bike.engine.idle_rpm * RPM_TO_RAD_S
    kinetic = 0.5 * bike.engine.crank_inertia_kg_m2 * (omega**2 - idle**2)
    assert work == pytest.approx(heat + kinetic)
    assert delay == sync
    # After an upshift the crank starts nearer the gearbox speed than idle.
    _, upshift, _, _ = model.engagement(5, speed, 4)
    assert abs(upshift) < work
    assert model.inertial_mass == pytest.approx(
        model.mass + bike.chassis.wheel_inertia_kg_m2 / bike.chassis.wheel_radius_m**2
    )
