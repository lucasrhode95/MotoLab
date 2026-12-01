"""The minimum of a mapped speed band is a share of the limit, chosen at import."""

import inspect
import time

import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError
from test_route_import import END, START, fake_provider

from motolab import api as api_module
from motolab.api import create_app
from motolab.domain import Route, RouteLookup, Settings
from motolab.optimizer import RouteModel
from motolab.physics import estimate_curve
from motolab.route_import import import_route
from motolab.storage import BUILTIN, Store

LIMIT = 16.0


def mapped_route(**extra):
    return Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "defaults": {"reference_speed_mps": 12.0},
            "speed_limits": [{"distance_m": 0, "max_speed_mps": LIMIT}],
            **extra,
        }
    )


def test_the_share_defaults_to_half_the_limit():
    route = mapped_route()
    assert route.min_speed_fraction == 0.5
    assert RouteLookup(route).band_at(100) == pytest.approx((8.0, 12.0, 16.0))


def test_the_minimum_follows_the_share_saved_on_the_route():
    route = mapped_route(min_speed_fraction=0.4)
    assert RouteLookup(route).band_at(100) == pytest.approx((6.4, 12.0, 16.0))
    saved = route.model_dump(mode="json")
    assert saved["min_speed_fraction"] == 0.4
    assert Route.model_validate(saved) == route


@pytest.mark.parametrize("share", [-0.1, 1.5])
def test_the_share_must_be_between_zero_and_one(share):
    assert mapped_route(min_speed_fraction=1.0).min_speed_fraction == 1.0
    with pytest.raises(ValidationError):
        mapped_route(min_speed_fraction=share)


def test_the_share_is_not_a_simulation_setting():
    assert "min_speed_fraction" not in Settings.model_fields
    assert list(inspect.signature(RouteLookup).parameters) == ["route"]


def test_the_route_model_uses_the_share_on_the_route(tmp_path):
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    curve = estimate_curve(vehicle.engine)
    settings = Settings()
    half = RouteModel(mapped_route(), vehicle, settings, curve)
    quarter = RouteModel(
        mapped_route(min_speed_fraction=0.25), vehicle, settings, curve
    )
    assert half.road["lower"][0] == pytest.approx(8.0)
    assert quarter.road["lower"][0] == pytest.approx(4.0)


def with_limits(fetch):
    """Add OSM node ids to the fake router and a 60 km/h road to Overpass."""

    def wrapped(url, params):
        reply = fetch(url, params)
        if "router" in url:
            reply["routes"][0]["legs"][0]["annotation"]["nodes"] = list(range(41))
        return reply

    wrapped.calls = fetch.calls
    return wrapped


def overpass(nodes):
    way = {"highway": "primary", "maxspeed": "60"}
    return {"elements": [{"type": "way", "id": 42, "nodes": nodes, "tags": way}]}


def test_the_importer_defaults_to_half_the_limit():
    route, _ = import_route(
        START, END, fetch=with_limits(fake_provider()), overpass_provider=overpass
    )
    assert route.min_speed_fraction == 0.5
    assert RouteLookup(route).band_at(100)[0] == pytest.approx(0.5 * 60 / 3.6)


def test_the_importer_saves_the_chosen_share_on_the_route():
    route, raw = import_route(
        START,
        END,
        fetch=with_limits(fake_provider()),
        overpass_provider=overpass,
        min_speed_fraction=0.4,
    )
    assert route.min_speed_fraction == 0.4
    assert RouteLookup(route).band_at(100)[0] == pytest.approx(0.4 * 60 / 3.6)
    assert route.model_dump(mode="json")["min_speed_fraction"] == 0.4


BODY = {
    "start": {"latitude": START.latitude, "longitude": START.longitude},
    "end": {"latitude": END.latitude, "longitude": END.longitude},
}


def finished(api, job):
    for _ in range(200):
        reply = api.get(f"/api/routes/imports/{job}").json()
        if reply["status"] != "running":
            return reply
        time.sleep(0.05)
    raise AssertionError("The import job never finished")


def test_the_import_endpoint_passes_the_share_on(tmp_path, monkeypatch):
    seen = []

    def fake_import(start, end, **options):
        seen.append(options["min_speed_fraction"])
        return import_route(start, end, fetch=fake_provider())

    monkeypatch.setattr(api_module, "import_route", fake_import)
    with TestClient(create_app(tmp_path)) as api:
        for body in ({**BODY, "min_speed_fraction": 0.3}, BODY):
            job = api.post("/api/routes/imports", json=body)
            assert job.status_code == 202, job.text
            assert finished(api, job.json()["id"])["status"] == "completed"
        assert seen == [0.3, 0.5]
        for share in (-0.1, 1.5):
            reply = api.post(
                "/api/routes/imports", json={**BODY, "min_speed_fraction": share}
            )
            assert reply.status_code == 422
