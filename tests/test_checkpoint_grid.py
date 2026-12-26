"""Every checkpoint sits on one distance grid: the multiples of the minimum step.

Events, speed-target changes and road-condition changes move to the nearest
grid point. Profile samples (elevation, curvature, weather) never force a
checkpoint; each interval reads them across its own span. The route end is the
one checkpoint off the grid.
"""

import pytest

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.lights.events import signal_events
from motor_lab.planning.mesh import grid_route
from motor_lab.planning.route_model import RouteModel
from motor_lab.planning.solve import solve
from motor_lab.road import RouteLookup
from motor_lab.route import Route
from motor_lab.settings import Draft, Settings
from motor_lab.storage import BUILTIN, Store, simulated_route

LENGTH = 1234.56


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def on_grid(distance, step):
    return abs(distance / step - round(distance / step)) < 1e-9


def busy_route():
    """Off-grid events, speed changes, a wet stretch and dense profile samples."""
    points = {}
    for index in range(34):  # elevation every 37.3 m
        distance = round(index * 37.3, 2)
        points.setdefault(distance, {})["elevation_m"] = 0.02 * distance
    for index in range(123):  # curvature every 10 m, off the grid
        distance = round(3.7 + index * 10, 2)
        points.setdefault(distance, {})["curvature_per_m"] = 0.002 * (index % 2)
    points.setdefault(0.0, {}).update(
        {"reference_speed_mps": 12.0, "max_speed_mps": 16.0}
    )
    points.setdefault(400.37, {})["max_speed_mps"] = 11.0
    points.setdefault(800.6, {})["road_condition"] = "wet"
    points[LENGTH] = {"elevation_m": 0.02 * LENGTH}
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": LENGTH,
            "points": [
                {"distance_m": distance, **fields}
                for distance, fields in sorted(points.items())
            ],
            "events": [
                {"distance_m": 161.93, "kind": "stop_sign"},
                {"distance_m": 600.41, "kind": "traffic_light", "mode": "closed"},
                {"distance_m": 700.2, "kind": "traffic_light", "mode": "open"},
                {"distance_m": 1000.27, "kind": "traffic_light"},
            ],
        }
    )


def model(route, vehicle, **settings):
    settings = Settings(**settings)
    route = grid_route(route, settings.step_min_m)
    return RouteModel(
        route,
        vehicle,
        settings,
        estimate_curve(vehicle.engine),
        signals=signal_events(route),
    )


@pytest.mark.parametrize("step", [0.5, 1.0, 1.5, 2.0])
def test_every_checkpoint_sits_on_the_grid_except_the_route_end(vehicle, step):
    stations = model(busy_route(), vehicle, step_min_m=step).stations
    assert stations[0] == 0
    assert stations[-1] == LENGTH
    assert all(b > a for a, b in zip(stations, stations[1:]))
    off_grid = [s for s in stations[:-1] if not on_grid(s, step)]
    assert off_grid == []
    # The last grid checkpoint keeps at least one step before the route end.
    assert LENGTH - stations[-2] >= step - 1e-9


@pytest.mark.parametrize(
    "step, expected",
    [
        (1.0, [162.0, 600.0, 700.0, 1000.0]),
        (0.5, [162.0, 600.5, 700.0, 1000.5]),
        (2.0, [162.0, 600.0, 700.0, 1000.0]),
    ],
)
def test_events_move_to_the_nearest_grid_point(step, expected):
    route = busy_route()
    snapped = grid_route(route, step)
    assert [event.distance_m for event in snapped.events] == expected
    # Only the events move; the profile and the length stay as authored.
    assert snapped.points == route.points
    assert snapped.length_m == LENGTH
    assert [event.kind for event in snapped.events] == [
        event.kind for event in route.events
    ]


def test_a_tie_goes_to_the_farther_grid_point_and_the_end_attracts_near_events():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300.4,
            "events": [
                {"distance_m": 100.5, "kind": "stop_sign"},
                {"distance_m": 300.1, "kind": "traffic_light", "mode": "open"},
            ],
        }
    )
    # The grid is 0, 1, ..., 299 and the end, 300.4. 300 is dropped: it would
    # leave a 0.4 m cell, shorter than one step.
    snapped = grid_route(route, 1.0)
    assert [event.distance_m for event in snapped.events] == [101.0, 300.4]


def test_the_solver_stops_at_the_snapped_events(vehicle):
    built = model(busy_route(), vehicle)
    stations = built.stations
    for distance in (162.0, 600.0, 400.0):
        assert distance in stations
    for distance in (161.93, 600.41, 400.37, 800.6):
        assert distance not in stations
    assert 801.0 in stations  # the wet stretch starts at 800.6
    assert stations.index(162.0) in built.waits
    assert stations.index(600.0) in built.waits
    assert stations.index(1000.0) in built.signal_stations
    # The speed limit changes at the snapped checkpoint.
    assert built.interval_road(399.0, 400.0).band[2] == pytest.approx(16.0)
    assert built.interval_road(400.0, 401.0).band[2] == pytest.approx(11.0)


def test_profile_samples_do_not_force_checkpoints(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 3000,
            "points": [
                {"distance_m": round(3.7 + index * 10, 2), "curvature_per_m": 0.001}
                for index in range(300)
            ],
        }
    )
    built = model(
        route, vehicle, start_speed_mps=10, finish="rolling", interval_budget=40
    )
    assert len(built.stations) - 1 <= 40
    assert all(on_grid(s, 1.0) for s in built.stations)


def test_an_interval_still_reads_the_samples_inside_it(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "points": [
                {"distance_m": 0, "elevation_m": 0},
                {"distance_m": 503.3, "elevation_m": 5, "curvature_per_m": 0.02},
                {"distance_m": 503.4, "curvature_per_m": 0},
                {"distance_m": 1000, "elevation_m": 5},
            ],
        }
    )
    built = model(route, vehicle, start_speed_mps=10, finish="rolling")
    index = next(
        i
        for i, (a, b) in enumerate(zip(built.stations, built.stations[1:]))
        if a < 503.3 < b
    )
    # The sharpest curvature inside the interval still limits it.
    assert built.road["curvature"][index] == pytest.approx(0.02)


def test_grade_changes_still_refine_the_mesh(vehicle):
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 2000,
            "points": [
                {"distance_m": 0, "elevation_m": 0},
                {"distance_m": 1000.4, "elevation_m": 0},
                {"distance_m": 2000, "elevation_m": 60},
            ],
        }
    )
    stations = model(
        route, vehicle, start_speed_mps=14, finish="rolling", interval_budget=40
    ).stations
    assert 1000.4 not in stations
    cells = list(zip(stations, stations[1:]))
    near = [b - a for a, b in cells if abs((a + b) / 2 - 1000.4) <= 120]
    far = [b - a for a, b in cells if abs((a + b) / 2 - 1000.4) > 200]
    assert near and max(near) <= 25
    assert max(far) > 25


@pytest.mark.parametrize(
    "events",
    [
        # 100 and 106 both round to 100 on a 20 m grid.
        [
            {"distance_m": 100, "kind": "stop_sign"},
            {"distance_m": 106, "kind": "give_way"},
        ],
        # A stop 6 m in rounds onto the start.
        [{"distance_m": 6, "kind": "stop_sign"}],
    ],
)
def test_a_step_too_coarse_for_the_events_is_refused(events):
    route = Route.model_validate(
        {"schema_version": 1, "length_m": 500, "events": events}
    )
    with pytest.raises(ValueError, match="minimum distance step"):
        grid_route(route, 20.0)


def test_the_run_stores_the_events_where_the_solver_puts_them():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "events": [{"distance_m": 500.3, "kind": "stop_sign"}],
        }
    )
    draft = Draft(route=route)
    assert [event.distance_m for event in simulated_route(draft).events] == [500.0]
    # The draft keeps what the user entered.
    assert draft.route.events[0].distance_m == 500.3


def test_the_sliver_machinery_is_gone():
    route = Route.model_validate({"schema_version": 1, "length_m": 100})
    assert not hasattr(RouteLookup(route), "knots")


def test_a_coarse_speed_grid_launches_past_a_profile_sample(vehicle):
    # Reduced from a 35.6 km imported commute coarsened to 2 m/s. An elevation
    # sample 2.65 m past a stop once split the launch into 1 m and 1.65 m
    # cells, too short for one coarse speed jump from rest.
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "points": [
                {"distance_m": 0, "elevation_m": 0},
                {"distance_m": 102.65, "elevation_m": -1.7},
                {"distance_m": 104.3, "max_speed_mps": 25.0},
                {"distance_m": 300, "elevation_m": -5.1},
            ],
            "events": [{"distance_m": 100, "kind": "stop_sign"}],
        }
    )
    settings = dict(
        speed_step_mps=2.0,
        finish="rolling",
        start_speed_mps=8,
    )
    stations = model(route, vehicle, **settings).stations
    assert 102.65 not in stations
    assert 104.0 in stations
    result = solve(route, vehicle, Settings(**settings))
    assert result["feasible"], result.get("reason")
