"""Cars are their own vehicle type that shares the motorcycle solver."""

import numpy as np
import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError

from motolab.api import create_app
from motolab.domain import Car, Motorcycle, Route, Settings, parse_vehicle
from motolab.optimizer import RouteModel, solve
from motolab.physics import G, drive_limits, estimate_curve
from motolab.storage import BUILTIN, BUILTIN_VEHICLES, Store

HB20 = "hyundai-hb20-1-6-at-2018"


@pytest.fixture(scope="module")
def store(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("cars"))


@pytest.fixture(scope="module")
def hb20(store):
    return store.vehicle(HB20)


@pytest.fixture(scope="module")
def bike(store):
    return store.vehicle(BUILTIN)


def flat(length_m, limit_mps, minimum=0.5):
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": length_m,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": limit_mps * minimum,
                    "reference_speed_mps": limit_mps,
                    "max_speed_mps": limit_mps,
                }
            ],
        }
    )


def chassis_with(vehicle, **changes):
    return {**vehicle.chassis.model_dump(mode="json"), **changes}


def test_the_catalog_lists_both_vehicle_types(store, hb20, bike):
    assert BUILTIN_VEHICLES == (BUILTIN, HB20)
    listed = {record["id"]: record for record in store.vehicles()}
    assert listed[BUILTIN]["builtin"] and listed[HB20]["builtin"]
    assert isinstance(bike, Motorcycle) and bike.kind == "motorcycle"
    assert isinstance(hb20, Car) and hb20.kind == "car"


def test_the_kind_selects_the_vehicle_model(hb20, bike):
    for vehicle in (hb20, bike):
        assert parse_vehicle(vehicle.model_dump(mode="json")) == vehicle
    data = hb20.model_dump(mode="json")
    del data["kind"]
    with pytest.raises(ValidationError):
        parse_vehicle(data)
    with pytest.raises(ValidationError):
        parse_vehicle({**data, "kind": "truck"})


def test_each_type_keeps_its_own_chassis_limits(hb20, bike):
    # A car is heavier than any motorcycle and a motorcycle lighter than any car.
    assert hb20.chassis.reference_mass_kg > 1000
    with pytest.raises(ValidationError):
        Motorcycle.model_validate(
            {**bike.model_dump(mode="json"), "chassis": chassis_with(hb20)}
        )
    with pytest.raises(ValidationError):
        Car.model_validate(
            {
                **hb20.model_dump(mode="json"),
                "chassis": chassis_with(hb20, reference_mass_kg=300),
            }
        )


def test_a_car_must_say_which_axle_drives(hb20):
    chassis = chassis_with(hb20)
    del chassis["drive_axle"]
    with pytest.raises(ValidationError):
        Car.model_validate({**hb20.model_dump(mode="json"), "chassis": chassis})


def test_the_hb20_mass_follows_the_reference_fuel(hb20):
    # 1,071 kg with 45 L of fuel in it, so an empty tank is lighter by that fuel.
    fuel_kg = 45 * hb20.fuel.density_kg_l
    assert hb20.mass_kg(0, 0) == pytest.approx(1071 - fuel_kg)
    assert hb20.mass_kg(fuel_kg, 0) == pytest.approx(1071)
    assert hb20.mass_kg(fuel_kg, 80) == pytest.approx(1151)


@pytest.mark.parametrize(
    ("axle", "expected"),
    [("front", 6000 - 500), ("rear", 4000 + 500), ("all", 10000)],
)
def test_the_driven_load_depends_on_the_axle(hb20, axle, expected):
    chassis = hb20.chassis.model_copy(update={"drive_axle": axle, "rear_share": 0.4})
    assert chassis.driven_load_n(10000, 500) == pytest.approx(expected)


def test_acceleration_unloads_a_front_drive_axle_and_loads_a_rear_drive_one(hb20):
    normal = hb20.mass_kg(0, 0) * G
    mass = hb20.mass_kg(0, 0)
    grip = {}
    for axle in ("front", "rear", "all"):
        chassis = hb20.chassis.model_copy(update={"drive_axle": axle})
        grip[axle] = [
            float(drive_limits(chassis, normal, 0.0, mass, a)[0]) for a in (0.0, 3.0)
        ]
    still_front, hard_front = grip["front"]
    still_rear, hard_rear = grip["rear"]
    assert hard_front < still_front
    assert hard_rear > still_rear
    assert grip["all"][0] == pytest.approx(grip["all"][1])
    # A front-drive car pulls its weight on the front axle: more than the rear share.
    assert still_front > still_rear


def test_the_hb20_engine_curve_matches_the_catalog(hb20):
    curve = estimate_curve(hb20.engine)
    assert curve.at(4500) == pytest.approx(16.0 * 9.80665)
    power_w = curve.at(6000) * 6000 * 2 * np.pi / 60
    assert power_w == pytest.approx(122 * 735.49875, rel=1e-3)


def test_the_hb20_has_a_plan_with_all_the_gears_in_use(hb20):
    result = solve(flat(3000, 25.0), hb20, Settings())
    assert result["feasible"], result.get("reason")
    gears = {sample["gear"] for sample in result["telemetry"]}
    assert {1, 2}.issubset(gears) and max(gears) >= 5
    assert result["summary"]["finish_speed_mps"] < 1.0


def test_the_hb20_burns_more_per_kilometre_when_it_cruises_faster(hb20):
    litres = {}
    for kph in (60, 80, 110):
        speed = kph / 3.6
        result = solve(
            flat(4000, speed, minimum=1.0),
            hb20,
            Settings(finish="rolling", start_speed_mps=speed),
        )
        assert result["feasible"], result.get("reason")
        litres[kph] = result["summary"]["fuel_l"] / 4.0
    assert litres[60] < litres[80] < litres[110]
    # Steady 80 km/h in a small hatchback: about 5 L/100 km, never 2 or 12.
    assert 0.03 < litres[80] < 0.09


def test_the_route_model_runs_the_car_physics(hb20):
    model = RouteModel(flat(500, 20.0), hb20, Settings(), estimate_curve(hb20.engine))
    assert model.mass == pytest.approx(
        hb20.mass_kg(10 * hb20.fuel.density_kg_l, 80), rel=0.01
    )


def test_the_api_stores_and_lists_a_car(tmp_path, hb20):
    copy = hb20.model_dump(mode="json")
    copy["name"] = "My car"
    with TestClient(create_app(tmp_path)) as api:
        created = api.post("/api/vehicles", json=copy)
        assert created.status_code == 201, created.text
        listed = {record["id"]: record for record in api.get("/api/vehicles").json()}
        assert listed[created.json()["id"]]["vehicle"]["kind"] == "car"
        assert HB20 in listed
        bad = {**copy, "chassis": {**copy["chassis"], "drive_axle": "middle"}}
        assert api.post("/api/vehicles", json=bad).status_code == 422


def test_the_clutch_engagement_time_is_part_of_every_shift(hb20, bike):
    def delay(vehicle, **drivetrain):
        changed = vehicle.model_copy(
            update={"drivetrain": vehicle.drivetrain.model_copy(update=drivetrain)}
        )
        model = RouteModel(
            flat(500, 20.0), changed, Settings(), estimate_curve(changed.engine)
        )
        return float(model.engagement(3, 15.0, 2)[0])

    for vehicle in (hb20, bike):
        slower = delay(
            vehicle, clutch_engage_s=vehicle.drivetrain.clutch_engage_s + 0.2
        )
        assert slower - delay(vehicle) == pytest.approx(0.2)
    # The car's own engagement time makes a shift cost little more than its shift time.
    assert hb20.drivetrain.clutch_engage_s < bike.drivetrain.clutch_engage_s
    assert delay(hb20) < hb20.drivetrain.shift_time_s + 0.3


def test_a_full_throttle_run_to_100_kph_is_in_the_catalog_range(hb20):
    # The catalog gives 11.0 s on gasoline. The solver's 0.5 m/s speed lattice
    # costs a second or two against the vehicle model's own 10.5 s.
    result = solve(
        flat(320, 45.0, minimum=0.0),
        hb20,
        Settings(objective="performance", finish="rolling", high_rpm_threshold=1.0),
    )
    assert result["feasible"], result.get("reason")
    telemetry = result["telemetry"]
    reached = next(s["time_s"] for s in telemetry if s["speed_mps"] >= 100 / 3.6)
    assert 10.5 < reached < 14.0


def downhill_start(length_m=400, drop_m=-6.0):
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": length_m,
            "points": [
                {"distance_m": 0, "elevation_m": 0},
                {"distance_m": length_m, "elevation_m": drop_m},
            ],
        }
    )


def test_a_coarse_speed_grid_can_launch_from_rest_downhill(hb20):
    # Reduced from a 37.7 km imported commute whose grid coarsens to 2 m/s:
    # on the -1.5% start no slip speed could reach the next grid speed inside
    # the 2 m launch cells, so the solve reported the route as infeasible.
    route = downhill_start()
    fine = solve(route, hb20, Settings(speed_step_mps=0.5, continuous_speeds="off"))
    coarse = solve(route, hb20, Settings(speed_step_mps=2.0, continuous_speeds="off"))
    assert fine["feasible"], fine.get("reason")
    assert coarse["feasible"], coarse.get("reason")
    # A real launch drives the route; creeping below first-gear idle speed
    # would take several times longer.
    assert coarse["summary"]["travel_time_s"] < 2 * fine["summary"]["travel_time_s"]


def test_automatic_speed_coarsening_keeps_a_standing_start(hb20, monkeypatch):
    # The same start through build_graph's own coarsening ladder, which is
    # what long routes actually hit.
    import motolab.optimizer as optimizer

    monkeypatch.setattr(optimizer, "MAX_TRANSITIONS", 100_000)
    result = solve(
        downhill_start(),
        hb20,
        Settings(speed_step_mps=0.5, continuous_speeds="off"),
    )
    assert result["feasible"], result.get("reason")
    assert result["solver"]["speed_step_mps"] == 2.0
    assert "coarser" in result["solver"]["detail"]
    assert result["summary"]["travel_time_s"] < 120
