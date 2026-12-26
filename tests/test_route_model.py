"""The grid of speeds and gears, and the moves between them."""

import numpy as np
import pytest
from routes import flat_route, light, make_route, stop_sign

from motor_lab.physics.forces import G, axles_of, drive_limits
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.planning.manual_edges import (
    clutch_open,
    in_gear,
    launching,
    rolling,
    segment,
)
from motor_lab.planning.score import SHIFT_COST_S
from motor_lab.route import Route
from motor_lab.settings import Settings


def interval(
    model: ManualModel, v0: float, v1: float, previous_gear: int, gear: int
) -> tuple[float, float, float] | None:
    """Time, fuel and cost of the first interval between two speeds.

    Gears are negative when declutched. None if the transition is infeasible.
    """
    grid = model.grid._replace(speeds=np.array([v0, v1], dtype=float))
    parts = model.machine, model.clutch, model.launch, model.road, grid
    edges = segment(*parts, 0, np.array([0]), np.array([1]), v0 == 0)

    def node(mode: int, column: int) -> int:
        option = model.launch_option(mode)
        if option is not None:
            return launching(grid, option, column)
        return (in_gear if mode > 0 else clutch_open)(grid, abs(mode), column)

    if gear < 0 and model.launch_option(previous_gear) is None:
        tail = rolling(grid, abs(previous_gear), 0)
    else:
        tail = node(previous_gear, 0)
    match = np.flatnonzero((edges.tails == tail) & (edges.heads == node(gear, 1)))
    if not len(match):
        return None
    best = match[np.argmin(edges.costs[match])]
    return edges.time_s[best], edges.fuel_kg[best], edges.costs[best]


def test_adaptive_grid_preserves_route_points_and_resolves_launch(bike):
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
    model = ManualModel(route, bike, Settings(), estimate_curve(bike.engine))
    # Profile samples are read across each interval, not kept as checkpoints.
    assert 12.5 not in model.stations
    assert all(s == int(s) for s in model.stations[:-1])
    assert model.stations[1] == 1.0
    assert max(b - a for a, b in zip(model.stations, model.stations[1:])) <= 100
    assert any(b - a >= 18 for a, b in zip(model.stations, model.stations[1:]))
    with pytest.raises(ValueError, match="minimum distance step"):
        Settings(step_min_m=5, step_max_m=4)


def test_declutched_gear_clicks_require_time_and_add_cost(bike):
    route = flat_route()
    model = ManualModel(
        route,
        bike,
        Settings(step_min_m=25, step_max_m=25),
        estimate_curve(bike.engine),
    )
    staying = interval(model, 9.0, 8.0, 1, -1)
    shifting = interval(model, 9.0, 8.0, 1, -5)
    assert shifting[0] == staying[0]
    assert shifting[1] == staying[1]
    assert shifting[2] - staying[2] == pytest.approx(
        4 * SHIFT_COST_S / model.score.time_scale
    )
    assert interval(model, 30.0, 27.0, -1, -2) is not None
    assert interval(model, 30.0, 27.0, -1, -5) is None
    assert interval(model, 8.0, 7.0, -1, 5) is None


def test_glides_split_by_start_station_match_one_pass(bike):
    model = ManualModel(flat_route(), bike, Settings(), estimate_curve(bike.engine))
    whole = model.all_glides()
    middle = len(model.intervals) // 3
    head, tail = model.all_glides(0, middle), model.all_glides(middle)
    for name in ("tails", "heads", "costs", "span"):
        assert np.array_equal(
            getattr(whole, name),
            np.concatenate([getattr(head, name), getattr(tail, name)]),
        )


def test_oversized_grid_fails_before_the_full_glide_pass(bike, monkeypatch):
    from motor_lab.planning import route_model

    model = ManualModel(flat_route(), bike, Settings(), estimate_curve(bike.engine))
    monkeypatch.setattr(route_model, "MAX_TRANSITIONS", 1)
    stages = []
    with pytest.raises(route_model.GridTooLarge):
        model.build(lambda stage, done, total: stages.append(stage))
    # Only the cheap probe ran; the slow glide stage never started.
    assert "glides" not in stages


def test_shift_can_finish_across_short_control_intervals(bike):
    model = ManualModel(flat_route(), bike, Settings(), estimate_curve(bike.engine))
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
        model.expand_shift(start, span, model.speeds[speed], v1, prior + 1, gear)
    )
    assert len(rows) >= 2
    clicks = [row.phase.click_at_s for row in rows if row.phase.click_at_s is not None]
    assert len(clicks) == 1
    assert rows[-1].phase.locks_at_s == rows[-1].time_s and rows[-1].phase.heat_j > 0
    assert sum(row.time_s for row in rows) == pytest.approx(edges.time_s[index])
    assert rows[-1].drive_n < 0


def test_road_condition_points_and_override(bike):
    route = make_route(
        # The first value also covers the start.
        1000,
        points=[
            {"distance_m": 200, "road_condition": "wet"},
            {"distance_m": 500, "road_condition": "dry"},
        ],
    )
    settings = Settings(
        wet_grip_multiplier=0.6,
        brake_threshold=0.2,
        corner_threshold=0.35,
    )
    curve = estimate_curve(bike.engine)
    model = ManualModel(route, bike, settings, curve)
    station = model.stations.index(500)
    assert all(model.wet_road[:station]) and not any(model.wet_road[station:])
    assert model.road.grip[0] == pytest.approx(0.6 * model.road.grip[station])
    assert model.road.brake_capacity[0] < model.road.brake_capacity[station]
    assert (model.score.brake_threshold, model.score.corner_threshold) == (0.2, 0.35)
    corrected = Route.model_validate(
        {
            **route.model_dump(),
            "points": [
                *route.model_dump()["points"],
                {"distance_m": 701.3, "road_condition": "wet"},
                {"distance_m": 799.5, "road_condition": "dry"},
            ],
        }
    )
    adjusted = ManualModel(corrected, bike, settings, curve)
    # Condition edges move to the nearest grid point; a tie goes to the farther.
    start, end = (adjusted.stations.index(distance) for distance in (701.0, 800.0))
    assert all(adjusted.wet_road[start:end]) and not adjusted.wet_road[end]
    for condition, wet in (("dry", False), ("wet", True)):
        override = ManualModel(
            route.model_copy(update={"road_condition_override": condition}),
            bike,
            settings,
            curve,
        )
        assert set(override.wet_road) == {wet}


def test_a_wet_road_dries_linearly_with_rain_age(bike):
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
        model = ManualModel(route, bike, settings, estimate_curve(bike.engine))
        return model.road.grip_scale[0]

    # A blank age is fully wet.
    assert grip_scale(None) == pytest.approx(0.6)
    assert grip_scale(1, override=True) == pytest.approx(0.8)
    assert grip_scale(1) == pytest.approx(0.8)
    assert grip_scale(3) == pytest.approx(1.0)


def test_open_signal_has_no_route_model_effect(bike):
    base = make_route(500)
    opened = make_route(500, events=[light(250, mode="open", wait_s=30)])
    settings = Settings()
    baseline = ManualModel(base, bike, settings, estimate_curve(bike.engine))
    with_open_signal = ManualModel(opened, bike, settings, estimate_curve(bike.engine))
    assert with_open_signal.stations == baseline.stations
    assert with_open_signal.waits == baseline.waits


def test_closed_signal_has_same_stop_and_wait_as_stop_sign(bike):
    stop = make_route(500, events=[stop_sign(250, wait_s=8)])
    signal = make_route(500, events=[light(250, mode="closed", wait_s=8)])
    settings = Settings()
    stop_model = ManualModel(stop, bike, settings, estimate_curve(bike.engine))
    signal_model = ManualModel(signal, bike, settings, estimate_curve(bike.engine))
    assert signal_model.stations == stop_model.stations
    assert signal_model.waits == stop_model.waits


def test_launch_traction_wheelie_and_clutch_capacity(bike):
    chassis = bike.chassis
    mass = 207
    normal, axles = mass * G, axles_of(chassis)
    traction, front = drive_limits(axles, normal, 0.0, mass, 0.0)
    assert traction == pytest.approx(
        chassis.grip_coefficient * normal * chassis.rear_share
    )
    assert front == pytest.approx(normal * (1 - chassis.rear_share))
    wheelie_accel = (
        G * (1 - chassis.rear_share) * chassis.wheelbase_m / chassis.cg_height_m
    )
    assert drive_limits(axles, normal, 0.0, mass, wheelie_accel)[1] == pytest.approx(0)
    assert drive_limits(axles, normal, 0.0, mass, wheelie_accel + 1)[1] < 0

    route = flat_route()
    curve = estimate_curve(bike.engine)
    baseline = ManualModel(route, bike, Settings(), curve)

    def accepts(model, speed):
        option = model.gear_count + len(model.launch_rpms)
        landing = option if speed * model.rpm_factors[0] < model.launch_rpms[-1] else 1
        return interval(model, 0, speed, option, landing) is not None

    assert accepts(baseline, 3.0)
    for limited in (
        bike.model_copy(
            update={
                "drivetrain": bike.drivetrain.model_copy(
                    update={"clutch_capacity_nm": 4}
                )
            }
        ),
        bike.model_copy(
            update={"chassis": chassis.model_copy(update={"grip_coefficient": 0.15})}
        ),
        bike.model_copy(
            update={
                "chassis": chassis.model_copy(
                    update={"rear_share": 0.8, "cg_height_m": 0.9}
                )
            }
        ),
    ):
        assert not accepts(ManualModel(route, limited, Settings(), curve), 3.0)
