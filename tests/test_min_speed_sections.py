"""Minimum-speed sections: a manual minimum that works on mapped-limit routes."""

import pytest
from pydantic import ValidationError

from motolab.domain import Route, RouteLookup, Settings
from motolab.optimizer import solve
from motolab.storage import BUILTIN, Store

KMH = 1 / 3.6


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def road(**extra):
    """3 km road: 80 km/h limit for 2 km, then 50 km/h."""
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 3000,
            "defaults": {"reference_speed_mps": 22.0},
            "speed_limits": [
                {"distance_m": 0, "max_speed_mps": 80 * KMH},
                {"distance_m": 2000, "max_speed_mps": 50 * KMH},
            ],
            **extra,
        }
    )


def section(start_m, end_m, kmh):
    return {"start_m": start_m, "end_m": end_m, "min_speed_mps": kmh * KMH}


def minimum(route, distance):
    return RouteLookup(route).band_at(distance)[0]


def test_mapped_minimum_defaults_to_half_the_limit():
    route = road()
    assert route.min_speed_overrides == []
    assert minimum(route, 500) == pytest.approx(40 * KMH)
    assert minimum(route, 2500) == pytest.approx(25 * KMH)


def test_override_replaces_the_minimum_inside_its_section():
    route = road(min_speed_overrides=[section(1000, 2000, 60)])
    assert minimum(route, 999.9) == pytest.approx(40 * KMH)
    assert minimum(route, 1000) == pytest.approx(60 * KMH)
    assert minimum(route, 1999.9) == pytest.approx(60 * KMH)
    assert minimum(route, 2000) == pytest.approx(25 * KMH)  # end is exclusive
    assert minimum(route, 2500) == pytest.approx(25 * KMH)


def test_override_never_exceeds_the_limit_and_keeps_the_limit_as_maximum():
    route = road(min_speed_overrides=[section(0, 3000, 100)])
    lookup = RouteLookup(route)
    low, average, high = lookup.band_at(500)
    assert low == pytest.approx(80 * KMH) and high == pytest.approx(80 * KMH)
    assert low <= average <= high
    low, _, high = lookup.band_at(2500)
    assert low == pytest.approx(50 * KMH) and high == pytest.approx(50 * KMH)


def test_override_also_applies_without_mapped_limits():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 2000,
            "defaults": {
                "min_speed_mps": 6 * KMH,
                "reference_speed_mps": 22.0,
                "max_speed_mps": 100 * KMH,
            },
            "min_speed_overrides": [section(500, 1500, 60)],
        }
    )
    assert minimum(route, 100) == pytest.approx(6 * KMH)
    assert minimum(route, 1000) == pytest.approx(60 * KMH)
    assert minimum(route, 1700) == pytest.approx(6 * KMH)


@pytest.mark.parametrize(
    "sections",
    [
        [section(0, 1000, 60), section(900, 2000, 60)],  # overlap
        [section(1000, 1000, 60)],  # empty
        [section(1500, 1000, 60)],  # backwards
        [section(2500, 3500, 60)],  # past the end of the route
        [section(-1, 100, 60)],  # before the start
    ],
)
def test_invalid_sections_are_rejected(sections):
    # The field exists and accepts a valid section; only these inputs fail.
    assert road(min_speed_overrides=[section(100, 200, 60)]).min_speed_overrides
    with pytest.raises(ValidationError):
        road(min_speed_overrides=sections)


def test_sections_are_preserved_in_the_saved_route():
    route = road(min_speed_overrides=[section(1234.5, 2345.5, 55)])
    data = route.model_dump(mode="json")
    assert data["min_speed_overrides"] == [
        {"start_m": 1234.5, "end_m": 2345.5, "min_speed_mps": pytest.approx(55 * KMH)}
    ]
    assert Route.model_validate(data) == route
    assert Route.model_validate(road().model_dump(mode="json")).min_speed_overrides == []


def test_section_edges_are_mesh_knots():
    knots = RouteLookup(road(min_speed_overrides=[section(1234.5, 1500, 55)])).knots
    assert 1234.5 in knots and 1500 in knots


def test_solver_keeps_to_the_raised_minimum(vehicle):
    def route(**extra):
        return Route.model_validate(
            {
                "schema_version": 1,
                "length_m": 2500,
                "defaults": {"reference_speed_mps": 90 * KMH},
                "speed_limits": [{"distance_m": 0, "max_speed_mps": 100 * KMH}],
                **extra,
            }
        )

    settings = Settings(
        objective="economy", start_speed_mps=80 * KMH, finish="rolling"
    )
    plain = solve(route(), vehicle, settings)
    raised = solve(
        route(min_speed_overrides=[section(0, 2500, 80)]), vehicle, settings
    )
    assert plain["feasible"] and raised["feasible"], raised.get("reason")
    speeds = [s["speed_mps"] for s in raised["telemetry"] if s["distance_m"] > 300]
    assert min(speeds) >= 0.97 * 80 * KMH
    assert (
        raised["summary"]["travel_time_s"] <= plain["summary"]["travel_time_s"] + 1e-6
    )
