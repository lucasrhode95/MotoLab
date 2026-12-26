"""Cars are their own vehicle type that shares the motorcycle solver."""

import numpy as np
import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError
from routes import make_route

from motor_lab.api import create_app
from motor_lab.physics.forces import G, axles_of, drive_limits
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.planning.solve import solve
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, BUILTIN_VEHICLES
from motor_lab.vehicles import Car, Motorcycle, parse_vehicle

HB20 = "hyundai-hb20-1-6-at-2018"


def flat(length_m, limit_mps, minimum=0.5):
    return make_route(
        length_m,
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": limit_mps * minimum,
                "reference_speed_mps": limit_mps,
                "max_speed_mps": limit_mps,
            }
        ],
    )


def chassis_with(vehicle, **changes):
    return {**vehicle.chassis.model_dump(mode="json"), **changes}


def test_the_catalog_lists_both_vehicle_types(store, automatic, bike):
    assert BUILTIN_VEHICLES[:2] == (BUILTIN, HB20)
    listed = {record["id"]: record for record in store.vehicles()}
    assert listed[BUILTIN]["builtin"] and listed[HB20]["builtin"]
    assert isinstance(bike, Motorcycle) and bike.kind == "motorcycle"
    assert isinstance(automatic, Car) and automatic.kind == "car"


def test_the_kind_selects_the_vehicle_model(automatic, bike):
    for vehicle in (automatic, bike):
        assert parse_vehicle(vehicle.model_dump(mode="json")) == vehicle
    data = automatic.model_dump(mode="json")
    del data["kind"]
    with pytest.raises(ValidationError):
        parse_vehicle(data)
    with pytest.raises(ValidationError):
        parse_vehicle({**data, "kind": "truck"})


def test_each_type_keeps_its_own_chassis_limits(automatic, bike):
    # A car is heavier than any motorcycle and a motorcycle lighter than any car.
    assert automatic.chassis.reference_mass_kg > 1000
    with pytest.raises(ValidationError):
        Motorcycle.model_validate(
            {**bike.model_dump(mode="json"), "chassis": chassis_with(automatic)}
        )
    with pytest.raises(ValidationError):
        Car.model_validate(
            {
                **automatic.model_dump(mode="json"),
                "chassis": chassis_with(automatic, reference_mass_kg=300),
            }
        )


def test_a_car_must_say_which_axle_drives(automatic):
    chassis = chassis_with(automatic)
    del chassis["drive_axle"]
    with pytest.raises(ValidationError):
        Car.model_validate({**automatic.model_dump(mode="json"), "chassis": chassis})


def test_the_hb20_mass_follows_the_reference_fuel(automatic):
    # 1,071 kg with 45 L of fuel in it, so an empty tank is lighter by that fuel.
    fuel_kg = 45 * automatic.fuel.density_kg_l
    assert automatic.mass_kg(0, 0) == pytest.approx(1071 - fuel_kg)
    assert automatic.mass_kg(fuel_kg, 0) == pytest.approx(1071)
    assert automatic.mass_kg(fuel_kg, 80) == pytest.approx(1151)


@pytest.mark.parametrize(
    ("axle", "expected"),
    [("front", 6000 - 500), ("rear", 4000 + 500), ("all", 10000)],
)
def test_the_driven_load_depends_on_the_axle(automatic, axle, expected):
    chassis = automatic.chassis.model_copy(
        update={"drive_axle": axle, "rear_share": 0.4}
    )
    share, transfer = chassis.driven_load
    assert 10000 * share + 500 * transfer == pytest.approx(expected)


def test_acceleration_unloads_a_front_drive_axle_and_loads_a_rear_drive_one(automatic):
    normal = automatic.mass_kg(0, 0) * G
    mass = automatic.mass_kg(0, 0)
    grip = {}
    for axle in ("front", "rear", "all"):
        chassis = automatic.chassis.model_copy(update={"drive_axle": axle})
        grip[axle] = [
            drive_limits(axles_of(chassis), normal, 0.0, mass, a)[0] for a in (0.0, 3.0)
        ]
    still_front, hard_front = grip["front"]
    still_rear, hard_rear = grip["rear"]
    assert hard_front < still_front
    assert hard_rear > still_rear
    assert grip["all"][0] == pytest.approx(grip["all"][1])
    # A front-drive car pulls its weight on the front axle: more than the rear share.
    assert still_front > still_rear


def test_the_hb20_engine_curve_matches_the_catalog(automatic):
    curve = estimate_curve(automatic.engine)
    assert curve.at(4500) == pytest.approx(16.0 * 9.80665)
    power_w = curve.at(6000) * 6000 * 2 * np.pi / 60
    assert power_w == pytest.approx(122 * 735.49875, rel=1e-3)


def test_the_hb20_has_a_plan_with_all_the_gears_in_use(automatic):
    result = solve(flat(3000, 25.0), automatic, Settings())
    assert result["feasible"], result.get("reason")
    gears = {sample["gear"] for sample in result["telemetry"]}
    assert {1, 2}.issubset(gears) and max(gears) >= 5
    assert result["summary"]["finish_speed_mps"] < 1.0


def test_the_hb20_burns_more_per_kilometre_when_it_cruises_faster(automatic):
    litres = {}
    for kph in (60, 80, 110):
        speed = kph / 3.6
        result = solve(
            flat(4000, speed, minimum=1.0),
            automatic,
            Settings(finish="rolling", start_speed_mps=speed),
        )
        assert result["feasible"], result.get("reason")
        litres[kph] = result["summary"]["fuel_l"] / 4.0
    assert litres[60] < litres[80] < litres[110]
    # Steady 80 km/h in a small hatchback: about 5 L/100 km, never 2 or 12.
    assert 0.03 < litres[80] < 0.09


def test_the_route_model_runs_the_car_physics(manual):
    model = ManualModel(
        flat(500, 20.0), manual, Settings(), estimate_curve(manual.engine)
    )
    assert model.mass == pytest.approx(
        manual.mass_kg(10 * manual.fuel.density_kg_l, 80), rel=0.01
    )


def test_the_api_stores_and_lists_a_car(tmp_path, automatic):
    copy = automatic.model_dump(mode="json")
    copy["name"] = "My car"
    with TestClient(create_app(tmp_path)) as api:
        created = api.post("/api/vehicles", json=copy)
        assert created.status_code == 201, created.text
        listed = {record["id"]: record for record in api.get("/api/vehicles").json()}
        assert listed[created.json()["id"]]["vehicle"]["kind"] == "car"
        assert HB20 in listed
        bad = {**copy, "chassis": {**copy["chassis"], "drive_axle": "middle"}}
        assert api.post("/api/vehicles", json=bad).status_code == 422


def test_the_clutch_engagement_time_is_part_of_every_shift(manual, bike):
    def delay(vehicle, **drivetrain):
        changed = vehicle.model_copy(
            update={"drivetrain": vehicle.drivetrain.model_copy(update=drivetrain)}
        )
        model = ManualModel(
            flat(500, 20.0), changed, Settings(), estimate_curve(changed.engine)
        )
        return model._engagement(3, 15.0, 2)[0]

    for vehicle in (manual, bike):
        slower = delay(
            vehicle, clutch_engage_s=vehicle.drivetrain.clutch_engage_s + 0.2
        )
        assert slower - delay(vehicle) == pytest.approx(0.2)
    # The car's own engagement time makes a shift cost little more than its shift time.
    assert manual.drivetrain.clutch_engage_s < bike.drivetrain.clutch_engage_s
    assert delay(manual) < manual.drivetrain.shift_time_s + 0.3


def downhill_start(length_m=400, drop_m=-6.0):
    return make_route(
        length_m,
        points=[
            {"distance_m": 0, "elevation_m": 0},
            {"distance_m": length_m, "elevation_m": drop_m},
        ],
    )


def test_a_coarse_speed_grid_can_launch_from_rest_downhill(automatic):
    # Reduced from a 37.7 km imported commute whose grid coarsens to 2 m/s:
    # on the -1.5% start no slip speed could reach the next grid speed inside
    # the 2 m launch cells, so the solve reported the route as infeasible.
    route = downhill_start()
    fine = solve(route, automatic, Settings(speed_step_mps=0.5))
    coarse = solve(route, automatic, Settings(speed_step_mps=2.0))
    assert fine["feasible"], fine.get("reason")
    assert coarse["feasible"], coarse.get("reason")
    # A real launch drives the route; creeping below first-gear idle speed
    # would take several times longer.
    assert coarse["summary"]["travel_time_s"] < 2 * fine["summary"]["travel_time_s"]


def test_automatic_speed_coarsening_keeps_a_standing_start(manual, monkeypatch):
    # The same start through build_graph's own coarsening ladder, which is
    # what long routes actually hit.
    from motor_lab.planning import route_model

    monkeypatch.setattr(route_model, "MAX_TRANSITIONS", 100_000)
    result = solve(
        downhill_start(),
        manual,
        Settings(speed_step_mps=0.5),
    )
    assert result["feasible"], result.get("reason")
    assert result["solver"]["speed_step_mps"] == 2.0
    assert "coarser" in result["solver"]["detail"]
    assert result["summary"]["travel_time_s"] < 120
