"""What a plan is charged for."""

import numpy as np
import pytest
from routes import flat_route, make_route, stop_sign

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.settings import Settings


@pytest.mark.parametrize(
    "objective,threshold",
    [("economy", 0.25), ("balanced", 0.30), ("performance", 0.50)],
)
def test_braking_cost_and_known_stop_approach(bike, objective, threshold):
    route = make_route(
        1000,
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": 10,
                "reference_speed_mps": 12,
                "max_speed_mps": 15,
            }
        ],
        events=[stop_sign(500)],
    )
    model = ManualModel(
        route, bike, Settings(objective=objective), estimate_curve(bike.engine)
    )
    capacity = 1000
    assert model.score.brake_cost(threshold * capacity, capacity, 2) == 0
    excess = model.score.brake_cost((threshold + 0.1) * capacity, capacity, 2)
    assert excess > 0
    assert model.score.brake_cost(
        (threshold + 0.2) * capacity, capacity, 2
    ) == pytest.approx(4 * excess)
    index = model.stations.index(500)
    lower, target, upper = model.intervals[index - 1].band
    assert 0 < lower == target < 10
    assert upper == 15
    assert model.intervals[index].band == (10, 12, 15)
    assert model.road["brake_capacity"][index - 1] == pytest.approx(
        bike.chassis.brake_limit_mps2 * model.mass
    )


def test_average_speed_deadband_preserves_independent_speed_limits(bike):
    route = flat_route()
    curve = estimate_curve(bike.engine)
    model = ManualModel(route, bike, Settings(), curve)
    band = (5.0, 10.0, 20.0)
    speeds = np.array([8.0, 9.0, 10.0, 11.0, 12.0, 21.0])
    assert model.score.tracking_cost(speeds, speeds, 2, band) == pytest.approx(
        [0.1, 0, 0, 0, 0.1, 9.2]
    )
    assert model.score.tracking_cost(8.0, 12.0, 2, band) == pytest.approx(1 / 60)
    assert model.score.tracking_cost(11.0, 11.0, 2, (5, 10, 10.5)) == pytest.approx(
        0.275
    )
    assert model.score.tracking_cost(
        12.0, 12.0, 2, (0, 10, float("inf"))
    ) == pytest.approx(0.1)
    exact = ManualModel(route, bike, Settings(reference_deadband=0), curve)
    assert exact.score.tracking_cost(9.0, 9.0, 2, band) == pytest.approx(0.1)


def test_engine_use_penalties(bike):
    route = make_route(500)
    curve = estimate_curve(bike.engine)
    settings = Settings(high_rpm_threshold=0.8, lug_load_threshold=0.25)
    model = ManualModel(route, bike, settings, curve)
    engine = bike.engine
    assert engine.idle_rpm == 1800
    # No penalty below the threshold; rising penalty toward the redline.
    assert (
        model.score.rev_cost(0.79 * engine.redline_rpm, 0.79 * engine.redline_rpm, 1.0)
        == 0
    )
    near = model.score.rev_cost(0.9 * engine.redline_rpm, 0.9 * engine.redline_rpm, 1.0)
    at = model.score.rev_cost(engine.redline_rpm, engine.redline_rpm, 1.0)
    assert 0 < near < at
    # The carburetor's lugging zone ends a quarter of the way from idle to
    # peak-power RPM, with full weight at idle fading to zero at the ceiling.
    idle = engine.idle_rpm
    assert model.score.lug_ceiling == pytest.approx(idle + 0.25 * (8000 - idle))
    middle = (idle + model.score.lug_ceiling) / 2
    assert model.score.lug_cost(idle, 0.2, 1.0) == 0
    assert model.score.lug_cost(model.score.lug_ceiling, 1.0, 1.0) == 0
    low, mid = (
        model.score.lug_cost(idle, 1.0, 1.0),
        model.score.lug_cost(middle, 1.0, 1.0),
    )
    assert low == pytest.approx(4 * mid) and low > 0
    off = ManualModel(route, bike, Settings(lug_ceiling_fraction=0), curve)
    assert off.score.lug_cost(idle, 1.0, 1.0) == 0


def test_tip_in_hesitates_longer_at_low_rpm_and_for_carburetors(bike, injected_bike):
    route = make_route(500)
    curve = estimate_curve(bike.engine)
    model = ManualModel(route, bike, Settings(), curve)
    low, low_fuel = model.score.tip_in(2000.0, 1.0, 1e-3, 10.0)
    high, high_fuel = model.score.tip_in(6000.0, 1.0, 1e-3, 10.0)
    assert low > high > 0 and low_fuel > high_fuel > 0
    assert model.score.tip_in(2000.0, 0.0, 1e-3, 10.0)[0] == 0
    # Full opening at 2000 RPM: 0.1 s + 10 cycles / (2000 / 120) = 0.7 s.
    assert low_fuel == pytest.approx(0.2 * 1e-3 * 0.7)
    efi = ManualModel(route, injected_bike, Settings(), curve)
    assert efi.score.tip_in(2000.0, 1.0, 1e-3, 10.0)[0] < low
    assert efi.score.lug_ceiling < model.score.lug_ceiling
