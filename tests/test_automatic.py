"""Automatic gearboxes: the converter, the shift map and whole plans."""

from itertools import pairwise

import numpy as np
import pytest
from pydantic import ValidationError

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.automatic import AutomaticModel, Converter
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.units import RPM_TO_RAD_S
from motor_lab.vehicles import Vehicle, parse_vehicle


@pytest.fixture(scope="module")
def car(tmp_path_factory) -> Vehicle:
    store = Store(tmp_path_factory.mktemp("automatic"))
    return store.vehicle("hyundai-hb20-1-6-at-2018")


@pytest.fixture(scope="module")
def model(car: Vehicle) -> AutomaticModel:
    return AutomaticModel(route(500), car, Settings(), estimate_curve(car.engine))


def route(length: float, speed: float = 60 / 3.6, **fields) -> Route:
    band = {"min_speed_mps": speed / 2, "reference_speed_mps": speed}
    start = {"distance_m": 0, "elevation_m": 0, "max_speed_mps": speed, **band}
    points = [start, *fields.pop("points", [])]
    return Route.model_validate(
        {"schema_version": 1, "length_m": length, "points": points, **fields}
    )


def settle(model: AutomaticModel, gear: int, rpm: float, pedal: float) -> int:
    """The gear picked from ``gear`` with the gearbox turning at ``rpm``."""
    speed = rpm / model.rpm_factors[gear - 1]
    return int(model._settle(np.array([gear]), np.array([speed]), pedal)[0])


def test_the_converter_stalls_where_the_vehicle_says(car):
    curve = estimate_curve(car.engine)
    converter = Converter(car.drivetrain, curve)
    full = float(curve.at(car.drivetrain.stall_rpm))
    speed, torque = converter.drive(0.0, full * car.drivetrain.stall_torque_ratio)
    assert speed / RPM_TO_RAD_S == pytest.approx(car.drivetrain.stall_rpm)
    assert torque == pytest.approx(full)


def test_the_converter_never_makes_power(car):
    converter = Converter(car.drivetrain, estimate_curve(car.engine))
    speed, torque = np.meshgrid(np.linspace(0, 600, 60), np.linspace(0.1, 280, 60))
    engine_speed, engine_torque = converter.drive(speed, torque)
    assert np.all(engine_speed >= speed)
    assert np.all(engine_speed * engine_torque >= speed * torque - 1e-6)
    multiplication = torque / engine_torque
    assert np.all((multiplication >= 1) & (multiplication <= 1.9 + 1e-9))


def test_a_heavier_foot_holds_the_gear_longer(model):
    assert settle(model, 3, 2800, 0.15) > 3
    assert settle(model, 3, 2800, 0.6) == 3
    assert settle(model, 3, 1900, 0.6) == 2
    assert settle(model, 3, 6100, 1.0) == 4


def test_the_shift_map_does_not_hunt(model):
    for pedal in (0.0, 0.3, 0.6, 1.0):
        for speed in np.arange(0.5, 45, 0.5):
            for prior in range(1, 7):
                gear = model._settle(np.array([prior]), np.array([speed]), pedal)
                again = model._settle(gear, np.array([speed]), pedal)
                assert again == gear or prior < gear < again


def test_a_gear_too_weak_for_the_demand_kicks_down(model):
    able = np.array([[True], [True], [False], [False], [False], [False]])
    rpm_in_sixth = 1500
    speed = np.array([rpm_in_sixth / model.rpm_factors[5]])
    assert model._settle(np.array([6]), speed, 0.15)[0] == 6
    assert model._settle(np.array([6]), speed, 0.15, able)[0] == 2


def test_waiting_in_drive_burns_more_than_neutral(model):
    in_drive = float(model._idle_flow(1.2))
    neutral = float(model.engine.idle_fuel(1.2))
    assert neutral < in_drive < 3 * neutral


@pytest.mark.parametrize(
    ("trip", "settings"),
    [
        (route(1500, events=[{"kind": "stop_sign", "distance_m": 700}]), Settings()),
        (
            route(
                2000,
                points=[
                    {"distance_m": 700, "elevation_m": 60},
                    {"distance_m": 1300, "elevation_m": 60},
                    {"distance_m": 2000, "elevation_m": 0},
                ],
            ),
            Settings(),
        ),
        (route(200), Settings(step_min_m=0.5, step_max_m=5)),
        (route(1200), Settings(start_speed_mps=50 / 3.6, finish="start_speed")),
    ],
    ids=["stop", "hill", "half-metre steps", "rolling"],
)
def test_plans_follow_the_shift_map(car, trip, settings):
    result = solve(trip, car, settings)
    assert result["feasible"], result.get("reason")
    # The gearbox decides: on the plan too, the map picks every gear.
    model = AutomaticModel(trip, car, settings, estimate_curve(car.engine))
    gears = [step["gear"] for step in result["plan"]]
    speeds = [step["start_speed_mps"] for step in result["plan"]]
    for (_, gear), speed in zip(pairwise([model.initial_gear, *gears]), speeds):
        rpm = speed * model.rpm_factors[gear - 1]
        assert rpm <= car.engine.redline_rpm
        assert gear == 1 or rpm >= 0.17 * model.rated_rpm
    factors = np.array(model.rpm_factors)
    for sample in result["rpm_trace"]:
        assert sample["rpm"] >= car.engine.idle_rpm - 1e-6
        if sample["clutch"]:
            turning = sample["speed_mps"] * factors
            assert min(abs(turning - sample["rpm"])) < 1


def test_an_automatic_uses_more_fuel_than_a_manual_in_traffic(car, tmp_path):
    manual = Store(tmp_path).vehicle("hyundai-hb20-1-6-mt-2018")
    events = [{"kind": "stop_sign", "distance_m": d} for d in (400, 900)]
    trip = route(1300, events=events)
    litres = [
        solve(trip, vehicle, Settings())["summary"]["fuel_l"]
        for vehicle in (car, manual)
    ]
    assert 1.05 < litres[0] / litres[1] < 1.6


def test_lights_plan_with_an_automatic(car):
    lights = [{"kind": "traffic_light", "distance_m": d} for d in (400, 800)]
    result = solve(route(1200, events=lights), car, Settings(signal_draws=100))
    assert result["feasible"], result.get("reason")
    assert result["expected"]["fuel_l"] > 0


def test_a_vehicle_must_say_which_gearbox_it_has(car, tmp_path):
    bike = Store(tmp_path).vehicle("haojue-chopper-road-150").model_dump(mode="json")
    data = car.model_dump(mode="json")
    assert parse_vehicle(data) == car
    with pytest.raises(ValidationError):
        parse_vehicle({**bike, "drivetrain": data["drivetrain"]})
    with pytest.raises(ValidationError):
        gearbox = {k: v for k, v in data["drivetrain"].items() if k != "kind"}
        parse_vehicle({**data, "drivetrain": gearbox})
