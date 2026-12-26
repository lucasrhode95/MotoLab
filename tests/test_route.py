"""What a route file may say, and the road read from it."""

import pytest
from routes import FLAT_BAND, flat_route, make_route

from motor_lab.road import RouteLookup
from motor_lab.route import Route


def test_route_lookup_and_terminal_speed_band():
    route = make_route(
        1000,
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": 3,
                "reference_speed_mps": 10,
                "max_speed_mps": 20,
            },
            {
                "distance_m": 120,
                "elevation_m": 12,
                "min_speed_mps": 5,
                "headwind_mps": 6,
            },
            {"distance_m": 650, "temperature_k": 299.15},
            {"distance_m": 1000, "min_speed_mps": 9},
        ],
    )
    lookup = RouteLookup(route)
    assert lookup.at(60).elevation_m == 6
    assert lookup.at(60).grade_sin == 0.1
    assert lookup.at(60).headwind_mps == 3
    assert lookup.at(325).temperature_k == pytest.approx(296.15)
    assert lookup.at(119.999).band == (3, 10, 20)
    assert lookup.at(120).band == (5, 10, 20)
    assert lookup.at(1000).grade_sin == -12 / 880
    with pytest.raises(ValueError, match="outside"):
        lookup.at(1000.01)


def test_the_minimum_and_maximum_clamp_a_traffic_average_outside_them():
    route = make_route(
        2000,
        points=[
            {
                "distance_m": 0,
                "min_speed_mps": 30 / 3.6,
                "reference_speed_mps": 15 / 3.6,
                "max_speed_mps": 60 / 3.6,
            },
            {"distance_m": 1000, "reference_speed_mps": 75 / 3.6},
        ],
    )
    lookup = RouteLookup(route)
    assert lookup.at(500).band == pytest.approx((30 / 3.6, 30 / 3.6, 60 / 3.6))
    assert lookup.at(1500).band == pytest.approx((30 / 3.6, 60 / 3.6, 60 / 3.6))


@pytest.mark.parametrize(
    "patch, message",
    [
        ({"length_m": 0}, "greater than"),
        ({"points": [{"distance_m": 10, "elevation_m": 20}]}, "Elevation change"),
        ({"points": [{"distance_m": 1010}]}, "distances must increase"),
        (
            {"points": [FLAT_BAND, {"distance_m": 400, "min_speed_mps": 30}]},
            "must not exceed the maximum at 400",
        ),
        (
            {"points": [{"distance_m": 500, "pressure_pa": 93000}]},
            "needs both endpoints",
        ),
        (
            {"points": [{"distance_m": 0, "max_speed_off": "after"}]},
            "needs a max_speed_mps value",
        ),
    ],
)
def test_invalid_routes(patch, message):
    data = flat_route().model_dump(exclude_none=True)
    with pytest.raises(ValueError, match=message):
        Route.model_validate({**data, **patch})


def test_rain_age_needs_a_wet_point():
    with pytest.raises(ValueError, match="needs a wet road_condition"):
        make_route(
            1000,
            points=[{"distance_m": 0, "road_condition": "dry", "rain_age_hours": 1}],
        )
