"""The bundled cars against their makers' figures and an official fuel test."""

import numpy as np
import pytest
from official_cycle import (
    CITY,
    ROAD,
    automatic_litres_per_100_km,
    automatic_sprint,
    litres_per_100_km,
    manual_flow,
    manual_sprint,
    speeds,
    top_speed_kph,
)

from motor_lab.physics.engine import AIR_REFERENCE, EngineModel, indicated_efficiency
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Fuel, Vehicle
from motor_lab.vehicles.engine import CatalogPower, CatalogTorque

EUROPEAN_GASOLINE = Fuel(
    name="Test gasoline", density_kg_l=0.745, lower_heating_value_mj_kg=42.9
)


@pytest.fixture(scope="module")
def store(tmp_path_factory) -> Store:
    return Store(tmp_path_factory.mktemp("official"))


@pytest.fixture(scope="module")
def manual(store: Store) -> Vehicle:
    return store.vehicle("hyundai-hb20-1-6-mt-2018")


def test_the_rebuilt_cycle_has_the_official_length():
    assert len(speeds(CITY)) - 1 == 195
    assert len(speeds(ROAD)) - 1 == 400
    assert 4 * speeds(CITY).sum() == pytest.approx(4052, rel=0.01)
    assert speeds(ROAD).sum() == pytest.approx(6955, rel=0.001)


def test_the_manual_matches_the_nedc(manual):
    # The Hyundai Solaris has the same engine and a gearbox of the same type.
    # Its official figures: 8.0 city, 4.8 road and 6.0 L/100 km overall. The
    # test starts with a cold engine.
    solaris = manual.model_copy(
        update={
            "fuel": EUROPEAN_GASOLINE,
            "drivetrain": manual.drivetrain.model_copy(
                update={
                    "gears": [3.769, 2.045, 1.370, 1.036, 0.794, 0.688],
                    "final_ratio": 4.267,
                }
            ),
        }
    )
    flow = manual_flow(solaris, 1260)
    city, road, combined = litres_per_100_km(solaris, flow, cold=True)
    assert city == pytest.approx(8.0, rel=0.05)
    assert road == pytest.approx(4.8, rel=0.20)
    assert combined == pytest.approx(6.0, rel=0.10)
    assert litres_per_100_km(solaris, flow)[0] < 0.95 * city


@pytest.mark.parametrize(
    ("name", "seconds", "top"),
    [
        ("hyundai-hb20-1-6-mt-2018", 9.7, 185),
        ("volkswagen-fusca-1600-1975", 18.3, 138),
    ],
)
def test_manual_cars_match_their_catalog_performance(store, name, seconds, top):
    vehicle = store.vehicle(name)
    mass = vehicle.chassis.reference_mass_kg + 80
    assert manual_sprint(vehicle, mass, 100) == pytest.approx(seconds, rel=0.08)
    assert top_speed_kph(vehicle, mass) == pytest.approx(top, rel=0.12)


def test_efficiency_follows_compression_and_cylinder_size(manual):
    engine = manual.engine
    squeezed = engine.model_copy(update={"compression_ratio": 8.0})
    split = engine.model_copy(update={"cylinders": 8})
    measured = engine.model_copy(update={"indicated_efficiency": 0.35})
    assert indicated_efficiency(squeezed) < indicated_efficiency(engine)
    assert indicated_efficiency(split) < indicated_efficiency(engine)
    assert indicated_efficiency(measured) == 0.35


def test_the_engine_follows_a_measured_fuel_map(manual):
    """EPA's 2.5 L engine, read off SAE 2015-01-1140, Fig. 10: rpm, N·m, g/kWh."""
    measured = np.array(
        [
            (1500, 50, 325),
            (2000, 25, 430),
            (2000, 50, 335),
            (2000, 100, 262),
            (3000, 50, 335),
            (3000, 100, 266),
            (3000, 175, 241),
            (4000, 100, 280),
            (4000, 200, 254),
            (5000, 100, 300),
            (5000, 200, 265),
        ]
    )
    engine = manual.engine.model_copy(
        update={
            "displacement_cc": 2457,
            "compression_ratio": 11.3,
            "peak_power": CatalogPower(value=138, unit="kW", rpm=6000),
            "peak_torque": CatalogTorque(value=250, unit="Nm", rpm=4500),
            "accessory_power_w": 0,
        }
    )
    fuel = Fuel(density_kg_l=0.757, lower_heating_value_mj_kg=41.047)
    model = EngineModel(engine, estimate_curve(engine), fuel)
    rpm, torque, bsfc = measured.T
    _, _, flow = model.operate(rpm, torque, AIR_REFERENCE)
    predicted = flow * 3.6e9 / (torque * rpm * np.pi / 30)
    error = predicted / bsfc - 1
    assert np.sqrt((error**2).mean()) < 0.05
    assert abs(error).max() < 0.12


def test_the_automatic_matches_the_nedc(store):
    # The Hyundai Solaris automatic: 8.9 city, 5.3 road and 6.6 L/100 km overall.
    # The official test starts with cold gearbox oil and an open converter, which
    # the model leaves out, so it must use less in the city.
    solaris = store.vehicle("hyundai-hb20-1-6-at-2018").model_copy(
        update={"fuel": EUROPEAN_GASOLINE}
    )
    city, road, combined = automatic_litres_per_100_km(solaris, 1298, cold=True)
    assert 7.9 < city < 8.9
    assert road == pytest.approx(5.3, rel=0.08)
    assert combined == pytest.approx(6.6, rel=0.05)


def test_the_automatic_sprint_agrees_with_a_simulation_in_time_steps(store):
    # The catalog says 11.0 s. Both miss it by the same amount: neither has the
    # torque limits a real gearbox computer sets in first gear and in shifts.
    vehicle = store.vehicle("hyundai-hb20-1-6-at-2018")
    mass = vehicle.chassis.reference_mass_kg + 80
    stepped = automatic_sprint(vehicle, mass, 100)
    assert 0.8 * 11.0 < stepped < 11.0
    settings = Settings(
        objective="performance",
        finish="rolling",
        high_rpm_threshold=1.0,
        payload_kg=mass - vehicle.mass_kg(10 * vehicle.fuel.density_kg_l, 0),
    )
    planned = solve(Route(schema_version=1, length_m=300), vehicle, settings)
    samples = planned["telemetry"]
    seconds = np.interp(
        100 / 3.6,
        [sample["speed_mps"] for sample in samples],
        [sample["time_s"] for sample in samples],
    )
    assert seconds == pytest.approx(stepped, rel=0.05)
