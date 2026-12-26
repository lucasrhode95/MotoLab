"""At import, the minimum speed points are a share of the mapped limit."""

import time

import pytest
from fastapi.testclient import TestClient
from test_route_import import END, START, fake_provider

from motor_lab import api as api_module
from motor_lab.api import create_app
from motor_lab.map_import.importer import import_route
from motor_lab.road import RouteLookup
from motor_lab.route import Route
from motor_lab.settings import Settings


def test_the_stored_share_only_reopens_the_map_page():
    # The route keeps the share for the map page; the targets are its points.
    assert "min_speed_fraction" not in Settings.model_fields
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 200,
            "points": [{"distance_m": 0, "max_speed_mps": 16.0}],
            "min_speed_fraction": 0.4,
        }
    )
    assert RouteLookup(route).band_at(100)[0] == 0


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
    assert RouteLookup(route).band_at(100)[0] == pytest.approx(0.5 * 60 / 3.6, abs=1e-4)
    assert RouteLookup(route).band_at(100)[2] == pytest.approx(60 / 3.6, abs=1e-4)


def test_the_importer_saves_the_chosen_share_on_the_route():
    route, raw = import_route(
        START,
        END,
        fetch=with_limits(fake_provider()),
        overpass_provider=overpass,
        min_speed_fraction=0.4,
        usual_speed_fraction=0.6,
    )
    plain, _ = import_route(START, END, fetch=with_limits(fake_provider()))
    minimum, average, _ = RouteLookup(route).band_at(100)
    assert minimum == pytest.approx(0.4 * 60 / 3.6, abs=1e-4)
    assert average == pytest.approx(0.6 / 0.8 * RouteLookup(plain).band_at(100)[1])
    assert (route.min_speed_fraction, route.usual_speed_fraction) == (0.4, 0.6)


def test_a_zero_share_adds_no_minimum_points():
    route, _ = import_route(
        START,
        END,
        fetch=with_limits(fake_provider()),
        overpass_provider=overpass,
        min_speed_fraction=0,
    )
    assert all(point.min_speed_mps is None for point in route.points)
    assert RouteLookup(route).band_at(100)[0] == 0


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
        seen.append((options["min_speed_fraction"], options["usual_speed_fraction"]))
        return import_route(start, end, fetch=fake_provider())

    monkeypatch.setattr(api_module, "import_route", fake_import)
    with TestClient(create_app(tmp_path)) as api:
        for body in (
            {**BODY, "min_speed_fraction": 0.3, "usual_speed_fraction": 0.9},
            BODY,
        ):
            job = api.post("/api/routes/imports", json=body)
            assert job.status_code == 202, job.text
            assert finished(api, job.json()["id"])["status"] == "completed"
        assert seen == [(0.3, 0.9), (0.5, 0.85)]
        for share in (-0.1, 1.5):
            reply = api.post(
                "/api/routes/imports", json={**BODY, "min_speed_fraction": share}
            )
            assert reply.status_code == 422
