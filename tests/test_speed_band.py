"""The mapped speed band's minimum is a configurable share of its maximum."""

import pytest

from motolab.domain import Route, RouteLookup, Settings
from motolab.optimizer import RouteModel
from motolab.physics import estimate_curve
from motolab.storage import BUILTIN, Store

LIMIT = 16.0


def mapped_route():
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "defaults": {"reference_speed_mps": 12.0},
            "speed_limits": [{"distance_m": 0, "max_speed_mps": LIMIT}],
        }
    )


def test_the_mapped_minimum_defaults_to_half_the_limit():
    assert Settings().min_speed_fraction == 0.5
    assert RouteLookup(mapped_route()).authored_band_at(100) == pytest.approx(
        (8.0, 12.0, 16.0)
    )


def test_the_mapped_minimum_follows_the_configured_share():
    lookup = RouteLookup(mapped_route(), 0.4)
    assert lookup.authored_band_at(100) == pytest.approx((6.4, 12.0, 16.0))
    assert lookup.band_at(100) == pytest.approx((6.4, 12.0, 16.0))


def test_the_route_model_uses_the_configured_minimum(tmp_path):
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    curve = estimate_curve(vehicle.engine)
    route = mapped_route()
    settings = Settings()
    half = RouteModel(route, vehicle, settings, curve)
    quarter = RouteModel(
        route,
        vehicle,
        settings.model_copy(update={"min_speed_fraction": 0.25}),
        curve,
    )
    assert half.road["lower"][0] == pytest.approx(8.0)
    assert quarter.road["lower"][0] == pytest.approx(4.0)
