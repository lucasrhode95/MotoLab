"""Every figure of a vehicle can be set, and setting it changes the simulation."""

from typing import Any

import numpy as np
import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError
from routes import make_route

from motor_lab.api import create_app
from motor_lab.physics.engine import EngineModel, indicated_efficiency
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.automatic import AutomaticModel, gearbox_of
from motor_lab.planning.automatic_motion import ride, settle, through_converter
from motor_lab.planning.manual import ManualModel
from motor_lab.planning.motion import governor
from motor_lab.planning.route_model import RouteModel
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle, parse_vehicle

ROAD = make_route(200)
AIR = 1.2


@pytest.fixture(scope="module")
def cars(tmp_path_factory) -> dict[str, dict[str, Any]]:
    store = Store(tmp_path_factory.mktemp("cars"))
    return {
        kind: store.vehicle(f"hyundai-hb20-1-6-{kind}-2018").model_dump()
        for kind in ("at", "mt")
    }


def changed(car: dict[str, Any], area: str, **values: Any) -> Vehicle:
    return parse_vehicle({**car, area: {**car[area], **values}})


def model(car: Vehicle) -> RouteModel:
    kind = {"manual": ManualModel, "automatic": AutomaticModel}[car.drivetrain.kind]
    return kind(ROAD, car, Settings(), estimate_curve(car.engine))


def idle_torque(car: Vehicle) -> float:
    return float(estimate_curve(car.engine).at(car.engine.idle_rpm))


def redline_torque(car: Vehicle) -> float:
    return float(estimate_curve(car.engine).at(car.engine.redline_rpm))


def fuel_flow(car: Vehicle, share: float) -> float:
    engine = EngineModel(car.engine, estimate_curve(car.engine), car.fuel)
    low, high = engine.limits(3000, AIR)
    return float(engine.operate(3000, low + share * (high - low), AIR)[2])


@pytest.mark.parametrize(
    ("values", "figure", "rises"),
    [
        ({"catalog_curve": {"idle_torque_share": 0.8}}, idle_torque, True),
        ({"catalog_curve": {"redline_torque_share": 0.5}}, redline_torque, False),
        ({"catalog_curve": {"redline_power_share": 0.5}}, redline_torque, False),
        ({"wall_heat_share": 0.25}, lambda c: indicated_efficiency(c.engine), False),
        (
            {"limiter_range_rpm": 1000},
            lambda c: governor(model(c).machine, 6000.0),
            False,
        ),
        ({"lowest_pull_rpm": 1500}, lambda c: c.engine.pull_rpm, True),
        (
            {"fuel_system": {"kind": "injection", "enrich_above_air": 0.5}},
            lambda c: fuel_flow(c, 0.75),
            True,
        ),
        (
            {"fuel_system": {"kind": "carburetor", "idle_blend_air": 0.6}},
            lambda c: fuel_flow(c, 0.3),
            True,
        ),
    ],
    ids=lambda value: next(iter(value)) if isinstance(value, dict) else "",
)
def test_engine_figures_change_the_engine(cars, values, figure, rises):
    base = (
        {"fuel_system": {"kind": values["fuel_system"]["kind"]}}
        if ("fuel_system" in values)
        else {}
    )
    before = figure(changed(cars["mt"], "engine", **base))
    after = figure(changed(cars["mt"], "engine", **values))
    assert after > before if rises else after < before


def test_the_clutch_limit_shortens_a_slow_engagement(cars):
    quick = model(changed(cars["mt"], "drivetrain", clutch_sync_max_s=0.01))
    usual = model(parse_vehicle(cars["mt"]))
    slipping = [m._engagement(2, 25.0, 0)[3] for m in (quick, usual)]
    assert slipping[0] < slipping[1]


def test_the_shift_map_and_the_lock_up_gear_are_the_cars_own(cars):
    eager = [
        {"pedal": 0, "up": 0.2, "down": 0.1},
        {"pedal": 1, "up": 0.5, "down": 0.2},
    ]
    car = changed(cars["at"], "drivetrain", shift_map=eager, lockup_from_gear=5)
    gears, usual = model(car), model(parse_vehicle(cars["at"]))
    speed, able = 2000 / usual.rpm_factors[2], np.ones(7, dtype=bool)
    picked, locked = [], []
    for m in (gears, usual):
        car = m.machine, m.gearbox
        picked.append(settle(*car, 3, speed, 0.5, able))
        locked.append(ride(*car, m.road, 0, speed, speed, 3, False).locked)
    assert picked[0] > picked[1]
    assert locked == [False, True]


def test_a_looser_converter_lets_the_engine_turn_faster(cars):
    rows = cars["at"]["drivetrain"]["converter"]
    loose = [{**row, "engine_speed": row["engine_speed"] * 1.2} for row in rows]
    fast, usual = (
        through_converter(gearbox_of(car, estimate_curve(car.engine)), 50.0, 60.0)
        for car in (
            changed(cars["at"], "drivetrain", converter=table)
            for table in (loose, rows)
        )
    )
    assert fast[0] > usual[0]


@pytest.mark.parametrize(
    ("table", "rows", "problem"),
    [
        ("converter", [(0.1, 1, 1), (0.9, 0, 1)], "starts at speed ratio 0"),
        ("converter", [(0, 1, 1), (0.5, 0.4, 1), (0.4, 0, 1)], "must rise"),
        ("shift_map", [(0, 0.3, 0.1), (0.9, 1, 0.5)], "from 0 to 1"),
        ("shift_map", [(0, 0.3, 0.1), (1, 0.5, 0.6)], "lower speeds"),
    ],
)
def test_impossible_tables_are_refused(cars, table, rows, problem):
    names = {
        "converter": ("speed_ratio", "gain_share", "engine_speed"),
        "shift_map": ("pedal", "up", "down"),
    }[table]
    rows = [dict(zip(names, row)) for row in rows]
    with pytest.raises(ValidationError, match=problem):
        changed(cars["at"], "drivetrain", **{table: rows})


@pytest.mark.parametrize(
    ("area", "field"),
    [
        ("engine", "crank_inertia_kg_m2"),
        ("drivetrain", "clutch_capacity_nm"),
        ("chassis", "wheelbase_m"),
    ],
)
def test_sizes_are_never_borrowed_from_another_vehicle(cars, area, field):
    car = {**cars["mt"], area: dict(cars["mt"][area])}
    del car[area][field]
    with pytest.raises(ValidationError, match=field):
        parse_vehicle(car)


def test_new_profiles_start_from_a_whole_vehicle(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        starters = client.get("/api/vehicles/starters").json()
        assert [car["kind"] for car in starters["vehicles"]] == ["motorcycle", "car"]
        car = starters["vehicles"][1]
        for part in starters["gearboxes"]:
            for system in starters["fuel_systems"]:
                body = {
                    **car,
                    "drivetrain": part,
                    "engine": {**car["engine"], "fuel_system": system},
                }
                assert client.post("/api/vehicles", json=body).status_code == 201
