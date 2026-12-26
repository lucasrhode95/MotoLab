from datetime import datetime, timedelta, timezone
from io import BytesIO
from urllib.parse import parse_qs

import numpy as np
import pytest
from fastapi.testclient import TestClient

from motor_lab.api import create_app
from motor_lab.map_import.geometry import (
    MAX_GRADE,
    WIND_HEIGHT_FACTOR,
    bearing,
    estimate_curvature,
    haversine,
    headwind,
    resample,
    route_track,
    smooth_elevation,
)
from motor_lab.map_import.importer import ELEVATION_SPACING_M, import_route
from motor_lab.map_import.places import Place
from motor_lab.map_import.web import (
    RATE_LIMIT_RETRIES,
    RATE_LIMIT_WAIT_S,
    ImportFailed,
    RateLimited,
)
from motor_lab.planning.solve import solve
from motor_lab.road import RouteLookup
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, Store

START, END = Place(-23.5000, -46.6000), Place(-23.5000, -46.5800)  # ~2 km east


def test_curvature_smooths_a_map_corner_and_preserves_straights():
    turn = route_track([(0, 0), (0, 0.001), (0.001, 0.001)], 220)
    curve = dict(estimate_curvature(turn))
    peak = max(curve, key=curve.get)
    assert peak == pytest.approx(110)
    assert curve[peak] == pytest.approx(0.14, abs=0.01)
    assert curve[min(curve)] == curve[max(curve)] == 0
    assert not dict(estimate_curvature(route_track([(0, 0), (0, 0.002)], 220)))


def test_address_search_maps_full_label_and_coordinates(tmp_path, monkeypatch):
    def fetch(url, params):
        assert url == "https://photon.komoot.io/api/"
        assert params == {"q": "Paulista 1578", "lat": -23.6, "lon": -46.6, "limit": 5}
        return {
            "features": [
                {
                    "geometry": {"coordinates": [-46.65, -23.56]},
                    "properties": {
                        "name": "MASP",
                        "street": "Avenida Paulista",
                        "housenumber": "1578",
                        "city": "São Paulo",
                        "state": "São Paulo",
                        "country": "Brasil",
                    },
                }
            ]
        }

    monkeypatch.setattr("motor_lab.map_import.places.fetch_json", fetch)
    with TestClient(create_app(tmp_path)) as client:
        response = client.post(
            "/api/routes/search",
            json={
                "query": " Paulista 1578 ",
                "near": {"latitude": -23.6, "longitude": -46.6},
            },
        )
        assert response.status_code == 200
        assert response.json()["matches"] == [
            {
                "label": "MASP, Avenida Paulista 1578, São Paulo, Brasil",
                "lat": -23.56,
                "lng": -46.65,
            }
        ]
        assert (
            client.post("/api/routes/search", json={"query": "  "}).status_code == 422
        )


def fake_provider(
    *, wind_from=90.0, elevation=lambda lat, lon: 700 + 0.0 * lat, rain=None
):
    """Stand-in for OSRM and Open-Meteo that answers like them."""
    calls = []

    def fetch(url, params):
        calls.append(url)
        if "router" in url:
            lons = np.linspace(START.longitude, END.longitude, 41)
            path = [[lon, START.latitude] for lon in lons]
            steps = haversine(START.latitude, lons[:-1], START.latitude, lons[1:])
            speed = np.where(np.arange(40) < 20, 11.0, 16.0)
            return {
                "code": "Ok",
                "routes": [
                    {
                        "geometry": {"coordinates": path},
                        "legs": [
                            {
                                "annotation": {
                                    "distance": steps.tolist(),
                                    "speed": speed.tolist(),
                                    "duration": (steps / speed).tolist(),
                                }
                            }
                        ],
                    }
                ],
            }
        latitudes = [float(x) for x in params["latitude"].split(",")]
        longitudes = [float(x) for x in params["longitude"].split(",")]
        if url.endswith("elevation"):
            return {
                "elevation": [elevation(a, b) for a, b in zip(latitudes, longitudes)]
            }
        base = datetime.now(timezone.utc).replace(minute=0, second=0, microsecond=0)
        hours = [
            (base + timedelta(hours=h)).strftime("%Y-%m-%dT%H:%M") for h in range(48)
        ]
        reply = {
            "hourly": {
                "time": hours,
                "temperature_2m": [25.0] * 48,
                "pressure_msl": [1013.25] * 48,
                "wind_speed_10m": [5.0] * 48,
                "wind_direction_10m": [wind_from] * 48,
            }
        }
        if rain is not None:
            reply["hourly"].update(rain=rain, showers=[0.0] * 48)
        return [reply] * len(latitudes) if len(latitudes) > 1 else reply

    fetch.calls = calls
    return fetch


def test_recent_rain_at_arrival_makes_a_wet_point():
    now = datetime.now(timezone.utc).replace(minute=0, second=0, microsecond=0)
    route, raw = import_route(
        START,
        END,
        departure=now + timedelta(minutes=30),
        fetch=fake_provider(rain=[0.0, 0.2] + [0.0] * 46),
    )
    assert route.points[0].road_condition == "wet"
    assert raw["weather"]


def test_geometry_helpers():
    assert haversine(0, 0, 0, 1) == pytest.approx(111_195, rel=1e-3)
    assert bearing(0, 0, 0, 1) == pytest.approx(90)
    assert bearing(0, 0, 1, 0) == pytest.approx(0)
    distances, lats, lons = resample([(0, 0), (0, 0.01)], 100)
    assert distances[-1] == pytest.approx(1112, rel=1e-3)
    assert np.all(np.diff(distances) <= 100 + 1e-6)
    # Wind from the direction of travel opposes the rider; from behind, it helps.
    assert headwind(10, 90, 90) == pytest.approx(10 * WIND_HEIGHT_FACTOR)
    assert headwind(10, 270, 90) == pytest.approx(-10 * WIND_HEIGHT_FACTOR)
    assert abs(headwind(10, 0, 90)) < 1e-9


def test_elevation_smoothing_removes_spikes_and_caps_grade():
    distances = np.arange(0, 1001, 50.0)
    heights = np.full(len(distances), 500.0)
    heights[10] = 540.0  # A bridge artefact in the terrain model.
    smoothed = smooth_elevation(distances, heights)
    grades = np.abs(np.diff(smoothed) / np.diff(distances))
    assert grades.max() <= MAX_GRADE + 1e-9
    assert smoothed.max() < 520


def test_route_events_use_osm_node_order_merge_signals_and_filter_direction():
    from motor_lab.map_import.overpass import route_events

    annotation = {
        "distance": [50.0, 20.0, 100.0, 100.0, 200.0],
        "nodes": [1, 2, 3, 4, 5, 6],
    }
    overpass = {
        "elements": [
            {"type": "node", "id": 2, "tags": {"highway": "traffic_signals"}},
            {"type": "node", "id": 3, "tags": {"crossing": "traffic_signals"}},
            {
                "type": "node",
                "id": 4,
                "tags": {"highway": "traffic_signals", "direction": "backward"},
            },
            {"type": "node", "id": 5, "tags": {"highway": "stop"}},
            {"type": "way", "id": 9, "nodes": [1, 2, 3, 4, 5, 6], "tags": {}},
        ]
    }
    events = route_events(annotation, overpass)
    assert len(events) == 2
    assert events[0]["distance_m"] == 50
    assert events[0]["source"] == "osm-node:2;osm-way:9"
    assert events[1]["distance_m"] == 267
    assert events[1]["kind"] == "stop_sign"


def test_signalized_crossing_uses_short_cycle_estimate():
    from motor_lab.map_import.overpass import route_events

    events = route_events(
        {"distance": [100.0, 100.0], "nodes": [1, 2, 3]},
        {
            "elements": [
                {"type": "node", "id": 2, "tags": {"crossing": "traffic_signals"}}
            ]
        },
    )
    assert events == [
        {
            "distance_m": 100.0,
            "source": "osm-node:2",
            "cycle_s": 75.0,
            "green_share": 0.6,
            "kind": "traffic_light",
        }
    ]


def test_route_events_are_stored_to_the_centimetre_like_points():
    from motor_lab.map_import.overpass import route_events

    def imported(tags):
        return route_events(
            {"distance": [100.0016, 100.0], "nodes": [1, 2, 3]},
            {"elements": [{"type": "node", "id": 2, "tags": tags}]},
        )[0]["distance_m"]

    assert imported({"highway": "traffic_signals"}) == 100.0
    # A stop sign sits 3 m before its node.
    assert imported({"highway": "stop"}) == 97.0


def test_mapped_limits_keep_boundaries_and_travel_direction():
    from motor_lab.map_import.osrm import usual_pace
    from motor_lab.map_import.overpass import mapped_speed_limits, speed_bands

    annotation = {"nodes": [1, 2, 3, 4, 5], "distance": [120.25, 90, 40, 31]}
    overpass = {
        "elements": [
            {
                "type": "way",
                "id": 1,
                "nodes": [1, 2],
                "tags": {
                    "highway": "primary",
                    "maxspeed:forward": "60",
                    "maxspeed:backward": "40",
                },
            },
            {
                "type": "way",
                "id": 2,
                "nodes": [3, 2],
                "tags": {
                    "highway": "primary",
                    "oneway": "-1",
                    "maxspeed:backward": "30 mph",
                },
            },
            {
                "type": "way",
                "id": 3,
                "nodes": [3, 4],
                "tags": {"highway": "residential"},
            },
            {
                "type": "way",
                "id": 4,
                "nodes": [4, 5],
                "tags": {
                    "highway": "secondary",
                    "maxspeed": "50",
                    "maxspeed:conditional": "30 @ (Mo-Fr)",
                },
            },
            {
                "type": "way",
                "id": 5,
                "nodes": [2, 4],
                "tags": {
                    "highway": "secondary",
                    "maxspeed": "75",
                },
            },
        ]
    }
    limits = mapped_speed_limits(annotation, overpass)
    assert limits == [
        {"distance_m": 0, "max_speed_mps": 60 / 3.6},
        {"distance_m": 120.25, "max_speed_mps": 30 * 0.44704},
        {"distance_m": 210.25, "max_speed_mps": None},
    ]
    # OSRM's 80% of a limit becomes 90%. Its guesses for other roads stay.
    ends = np.r_[0.0, np.cumsum(annotation["distance"])]
    assert usual_pace(ends, limits, 0.9) == pytest.approx([1.125, 1.125, 1, 1])
    bands = speed_bands(np.array([0.0, 100.0, 300.0]), np.array([10.13, 11.28]))
    assert bands[0][1] == pytest.approx((10.13 + 2 * 11.28) / 3)


def test_mapped_limits_become_minimum_and_maximum_points():
    from motor_lab.map_import.overpass import limit_targets

    assert limit_targets(
        [
            {"distance_m": 0, "max_speed_mps": 16},
            {"distance_m": 125.13, "max_speed_mps": None},
        ],
        0.5,
    ) == {
        0.0: {"max_speed_mps": 16, "min_speed_mps": 8},
        125.13: {
            "max_speed_mps": 16,
            "max_speed_off": "after",
            "min_speed_mps": 8,
            "min_speed_off": "after",
        },
    }
    # An unknown limit at the start switches the targets off before the first known one.
    assert limit_targets(
        [
            {"distance_m": 0, "max_speed_mps": None},
            {"distance_m": 50, "max_speed_mps": 16},
        ],
        0,
    ) == {50.0: {"max_speed_mps": 16, "max_speed_off": "before"}}


def test_imported_pace_outside_band_does_not_move_limit():
    from motor_lab.route import Route
    from motor_lab.storage import route_data

    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 1000,
            "points": [
                {
                    "distance_m": 0,
                    "min_speed_mps": 8,
                    "reference_speed_mps": 20.37,
                    "max_speed_mps": 16,
                },
                {
                    "distance_m": 125.13,
                    "min_speed_mps": 8,
                    "min_speed_off": "after",
                    "max_speed_mps": 16,
                    "max_speed_off": "after",
                },
            ],
        }
    )
    lookup = RouteLookup(Route.model_validate(route_data(route)))
    assert lookup.authored_band_at(120) == (8, 20.37, 16)
    assert lookup.band_at(120) == (8, 16, 16)
    assert lookup.authored_band_at(125.13) == (None, 20.37, None)
    assert lookup.band_at(125.13) == (0, 20.37, float("inf"))
    assert 125.13 in lookup.speed_knots


def test_overpass_failure_keeps_route_and_reports_warning():
    fetch = fake_provider()

    def route_with_node_ids(url, params):
        reply = fetch(url, params)
        if "router" in url:
            annotation = reply["routes"][0]["legs"][0]["annotation"]
            annotation["nodes"] = list(range(len(annotation["distance"]) + 1))
        return reply

    def unavailable(_node_ids):
        raise ImportFailed("Overpass timed out")

    route, raw = import_route(
        START,
        END,
        fetch=route_with_node_ids,
        overpass_provider=unavailable,
    )
    assert route.length_m > 0 and len(route.track) > 1
    assert route.events == []
    assert all(point.max_speed_mps is None for point in route.points)
    assert route.osm_data_status == "unavailable"
    assert raw["event_import_warning"] == "Overpass timed out"


def test_overpass_retries_node_query_on_mirror(monkeypatch):
    from motor_lab.map_import import overpass

    attempts = []

    def open_request(request, timeout):
        query = parse_qs(request.data.decode())["data"][0]
        assert "node(id:42,43)" in query
        attempts.append((request.full_url, timeout, query))
        if len(attempts) == 1:
            raise ConnectionResetError("first attempt")
        return BytesIO(b'{"elements":[]}')

    monkeypatch.setattr(overpass, "urlopen", open_request)
    assert overpass.fetch_overpass([42, 43]) == {"elements": []}
    servers = overpass.OVERPASS_SERVERS
    assert [(url, timeout) for url, timeout, _ in attempts] == [
        (servers[0][0], servers[0][1] + 10),
        (servers[1][0], servers[1][1] + 10),
    ]
    assert f"[timeout:{servers[1][1]}]" in attempts[-1][2]


ERROR_PAGE = b"""<?xml version="1.0" encoding="UTF-8"?>
<html><head><title>OSM3S Response</title></head><body>
<p><strong style="color:#FF0000">Error</strong>: runtime error: open64: 2 No such
file or directory /opt/osm/db//osm3s_osm_base Unix_Socket::7 </p>
</body></html>"""


def test_overpass_names_every_failed_server(monkeypatch):
    from urllib.error import HTTPError, URLError

    from motor_lab.map_import import overpass

    servers = [url for url, _ in overpass.OVERPASS_SERVERS]
    notes = []

    def open_request(request, timeout):
        if request.full_url == servers[0]:
            raise URLError(TimeoutError("timed out"))
        if request.full_url == servers[1]:
            raise HTTPError(
                request.full_url,
                504,
                "Gateway Time-out",
                {},
                BytesIO(
                    b"<html><head><title>504 Gateway Time-out</title></head></html>"
                ),
            )
        # A broken mirror answers 200 with an HTML error page.
        return BytesIO(ERROR_PAGE)

    monkeypatch.setattr(overpass, "urlopen", open_request)
    with pytest.raises(ImportFailed) as failure:
        overpass.fetch_overpass([42], notify=notes.append)
    message = str(failure.value)
    assert "overpass-api.de: timed out" in message
    assert "maps.mail.ru: HTTP 504, 504 Gateway Time-out" in message
    assert "overpass.private.coffee: runtime error: open64" in message
    assert "Expecting value" not in message
    assert len(notes) == 2


def test_overpass_stops_when_the_query_is_rejected(monkeypatch):
    from urllib.error import HTTPError

    from motor_lab.map_import import overpass

    attempts = []

    def open_request(request, timeout):
        attempts.append(request.full_url)
        raise HTTPError(request.full_url, 400, "Bad Request", {}, BytesIO(b""))

    monkeypatch.setattr(overpass, "urlopen", open_request)
    with pytest.raises(ImportFailed, match="HTTP 400, empty response"):
        overpass.fetch_overpass([42])
    assert attempts == [overpass.OVERPASS_SERVERS[0][0]]


def test_overpass_failure_recovers_an_exact_saved_route(tmp_path):
    store = Store(tmp_path)
    fetch = fake_provider()

    def with_nodes(url, params):
        reply = fetch(url, params)
        if "router" in url:
            reply["routes"][0]["legs"][0]["annotation"]["nodes"] = list(range(41))
        return reply

    def offline(_):
        raise ImportFailed("Overpass returned 502")

    route, raw = import_route(
        START,
        END,
        fetch=with_nodes,
        overpass_provider=lambda nodes: {
            "elements": [
                {
                    "type": "way",
                    "id": 42,
                    "nodes": nodes,
                    "tags": {"highway": "primary", "maxspeed": "60"},
                },
                {"type": "node", "id": 15, "tags": {"highway": "traffic_signals"}},
            ]
        },
    )
    key = store.save_import(route, raw)
    recovered, audit = import_route(
        START,
        END,
        fetch=with_nodes,
        overpass_provider=offline,
        cached_overpass=store.cached_overpass,
    )
    assert route.osm_data_status == "live"
    assert recovered.osm_data_status == "cached"
    assert recovered.events == route.events and len(recovered.events) == 1
    assert recovered.points == route.points
    assert route.points[0].max_speed_mps == pytest.approx(60 / 3.6, abs=1e-4)
    assert audit["overpass_cached_from"] == key
    annotation = raw["osrm"]["routes"][0]["legs"][0]["annotation"]
    assert (
        store.cached_overpass({**annotation, "nodes": annotation["nodes"][::-1]})
        is None
    )


def test_import_builds_a_route_the_simulator_accepts(tmp_path):
    fetch = fake_provider(
        wind_from=90.0, elevation=lambda lat, lon: 700 + (lon - START.longitude) * 2000
    )
    route, raw = import_route(
        START, END, departure=datetime.now(timezone.utc), name="Test trip", fetch=fetch
    )
    assert route.length_m == pytest.approx(2040, rel=0.02)
    geometry = raw["osrm"]["routes"][0]["geometry"]["coordinates"]
    assert [tuple(point[1:]) for point in route.track] == [
        (lat, lon) for lon, lat in geometry
    ]
    assert route.track[0][0] == 0
    assert route.track[-1][0] == route.length_m
    assert route.source and "OpenStreetMap" in route.source
    lookup = RouteLookup(route)
    # Elevation rises eastward; an eastbound rider climbs.
    assert lookup.at(1500).elevation_m > lookup.at(500).elevation_m
    # East wind at 5 m/s meets an eastbound rider at rider height.
    assert lookup.at(1000).headwind_mps == pytest.approx(
        5 * WIND_HEIGHT_FACTOR, abs=0.05
    )
    assert lookup.at(1000).temperature_k == pytest.approx(298.15)
    sample = lookup.at(1000)
    expected_pressure = (
        101325 * (1 - 0.0065 * sample.elevation_m / sample.temperature_k) ** 5.25588
    )
    assert sample.pressure_pa == pytest.approx(expected_pressure)
    # Routing speeds become the average speed: slower first half, faster second.
    assert lookup.at(300).band[1] < lookup.at(1800).band[1]
    assert set(raw) >= {"osrm", "elevation", "weather", "request", "providers"}
    store = Store(tmp_path)
    key = store.save_import(route, raw)
    assert (store.imports_root / key / "providers.json").is_file()
    vehicle = store.vehicle(BUILTIN)
    result = solve(route, vehicle, Settings(objective="economy"))
    assert result["feasible"]


def elevation_requests(**options):
    """Import the test route; return it and the longitudes sent for elevation."""
    provider, asked = (
        fake_provider(elevation=lambda lat, lon: 700 + (lon - START.longitude) * 2000),
        [],
    )

    def fetch(url, params):
        if url.endswith("elevation"):
            asked.extend(float(x) for x in params["longitude"].split(","))
        return provider(url, params)

    route, _ = import_route(START, END, fetch=fetch, **options)
    gaps = np.diff(
        haversine(START.latitude, START.longitude, START.latitude, np.array(asked))
    )
    return route, asked, gaps


def test_elevation_is_sampled_at_dem_resolution_and_interpolated():
    route, asked, gaps = elevation_requests()
    # About 2,040 m at no more than 90 m: 23 even gaps of about 89 m.
    assert len(asked) == 24
    assert gaps == pytest.approx(gaps.mean(), rel=0.01)
    assert gaps.max() <= ELEVATION_SPACING_M
    assert asked[0] == pytest.approx(START.longitude)
    assert asked[-1] == pytest.approx(END.longitude)
    # Every 50 m route point still gets a height, between the samples too.
    lookup = RouteLookup(route)
    assert lookup.at(1025).elevation_m > lookup.at(1000).elevation_m


def test_long_route_elevation_is_capped_and_spread_evenly(monkeypatch):
    # A 2 km route with a 5-point cap stands in for a route over 54 km.
    monkeypatch.setattr("motor_lab.map_import.importer.ELEVATION_MAX_POINTS", 5)
    route, asked, gaps = elevation_requests()
    assert len(asked) == 5
    assert gaps == pytest.approx(route.length_m / 4, rel=0.03)
    assert asked[-1] == pytest.approx(END.longitude)
    lookup = RouteLookup(route)
    assert lookup.at(1500).elevation_m > lookup.at(500).elevation_m


def test_import_without_departure_skips_weather():
    fetch = fake_provider()
    route, raw = import_route(START, END, fetch=fetch)
    assert "weather" not in raw
    assert not any("forecast" in url for url in fetch.calls)
    assert all(point.headwind_mps is None for point in route.points)


def test_map_preview_reuses_road_path_for_import(monkeypatch):
    from motor_lab.map_import import importer, osrm

    fake = fake_provider()
    for module in (importer, osrm):
        monkeypatch.setattr(module, "fetch_json", fake)
    osrm.requested_path.cache_clear()
    try:
        preview = osrm.preview_route(START, END)
        assert len(fake.calls) == 1
        route, _ = importer.import_route(START, END, fetch=fake)
        assert route.track == preview
        assert len([url for url in fake.calls if "router" in url]) == 1
    finally:
        osrm.requested_path.cache_clear()


def test_provider_errors_are_reported():
    def refusing(url, params):
        if "router" in url:
            return fake_provider()(url, params)
        return {"error": True, "reason": "Daily API request limit exceeded."}

    with pytest.raises(ImportFailed, match="limit exceeded"):
        import_route(START, END, fetch=refusing)


MINUTELY = (
    "api.open-meteo.com refused the request: Minutely API request limit exceeded."
)


def test_rate_limited_elevation_waits_a_minute_and_retries(monkeypatch):
    waits, notes = [], []
    monkeypatch.setattr("motor_lab.map_import.web.sleep", waits.append)
    provider, refused = fake_provider(), []

    def throttled(url, params):
        if url.endswith("elevation") and not refused:
            refused.append(url)
            raise RateLimited(MINUTELY)
        return provider(url, params)

    def progress(step, done=None, total=None, note=None):
        if note is not None:
            notes.append((step, note))

    route, _ = import_route(START, END, fetch=throttled, progress=progress)
    assert route.length_m > 0
    # The wait counts down one second at a time, then the note clears.
    assert waits == [1] * RATE_LIMIT_WAIT_S
    assert notes == [
        ("elevation", f"api.open-meteo.com rate limit reached. Retrying in {left} s.")
        for left in range(RATE_LIMIT_WAIT_S, 0, -1)
    ] + [("elevation", "")]


def test_rate_limit_that_persists_fails_the_import(monkeypatch):
    waits = []
    monkeypatch.setattr("motor_lab.map_import.web.sleep", waits.append)
    provider = fake_provider()

    def throttled(url, params):
        if url.endswith("elevation"):
            raise RateLimited(MINUTELY)
        return provider(url, params)

    with pytest.raises(RateLimited, match="Minutely"):
        import_route(START, END, fetch=throttled)
    assert sum(waits) == RATE_LIMIT_RETRIES * RATE_LIMIT_WAIT_S


@pytest.mark.parametrize("quota", ["Hourly", "Daily"])
def test_a_spent_quota_fails_at_once(monkeypatch, quota):
    waits = []
    monkeypatch.setattr("motor_lab.map_import.web.sleep", waits.append)
    provider = fake_provider()

    def spent(url, params):
        if url.endswith("elevation"):
            raise RateLimited(MINUTELY.replace("Minutely", quota))
        return provider(url, params)

    with pytest.raises(RateLimited, match=quota):
        import_route(START, END, fetch=spent)
    assert not waits


def test_http_429_is_reported_as_a_rate_limit(monkeypatch):
    from urllib.error import HTTPError

    from motor_lab.map_import.importer import ELEVATION_URL
    from motor_lab.map_import.web import fetch_json

    def refuse(request, timeout):
        raise HTTPError(
            request.full_url,
            429,
            "Too Many Requests",
            {},
            BytesIO(
                b'{"error": true, "reason": "Minutely API request limit exceeded."}'
            ),
        )

    monkeypatch.setattr("motor_lab.map_import.web.urlopen", refuse)
    with pytest.raises(RateLimited, match=MINUTELY):
        fetch_json(ELEVATION_URL, {"latitude": "0", "longitude": "0"})


@pytest.mark.parametrize(
    "pasted",
    [
        "-25.59629, -49.40125",
        "-25.59629,-49.40125",
        " -25.59629   -49.40125 ",
        "(-25.59629, -49.40125)",
        "-25.59629; -49.40125",
    ],
)
def test_address_search_accepts_pasted_coordinates_without_a_lookup(
    tmp_path, monkeypatch, pasted
):
    def fetch(url, params):
        raise AssertionError("A coordinate pair needs no geocoder")

    monkeypatch.setattr("motor_lab.map_import.places.fetch_json", fetch)
    with TestClient(create_app(tmp_path)) as client:
        response = client.post("/api/routes/search", json={"query": pasted})
    assert response.status_code == 200
    assert response.json()["matches"] == [
        {"label": "-25.59629, -49.40125", "lat": -25.59629, "lng": -49.40125}
    ]


@pytest.mark.parametrize(
    "text",
    [
        "Rua 25, 49",  # house numbers, not a position
        "-25, -49",  # Google Maps always gives decimals
        "95.1, 20.2",  # latitude beyond the poles
        "10.5, 190.5",  # longitude beyond the date line
        "Rua Alfredo Mattioli, 100.5",
    ],
)
def test_address_search_still_looks_up_text_that_is_not_a_coordinate_pair(
    tmp_path, monkeypatch, text
):
    asked = []

    def fetch(url, params):
        asked.append(params["q"])
        return {"features": []}

    monkeypatch.setattr("motor_lab.map_import.places.fetch_json", fetch)
    with TestClient(create_app(tmp_path)) as client:
        response = client.post("/api/routes/search", json={"query": text})
    assert response.json()["matches"] == []
    assert asked == [text]


@pytest.mark.parametrize(
    "pasted",
    [
        "25°34'39.3\"S 49°23'43.4\"W",
        "25°34'39.3\"S, 49°23'43.4\"W",
        "25° 34′ 39.3″ S, 49° 23′ 43.4″ W",
        "25°34'39.3\"s 49°23'43.4\"w",
        "49°23'43.4\"W 25°34'39.3\"S",
    ],
)
def test_address_search_accepts_pasted_degrees_minutes_seconds(
    tmp_path, monkeypatch, pasted
):
    def fetch(url, params):
        raise AssertionError("A coordinate pair needs no geocoder")

    monkeypatch.setattr("motor_lab.map_import.places.fetch_json", fetch)
    with TestClient(create_app(tmp_path)) as client:
        response = client.post("/api/routes/search", json={"query": pasted})
    (match,) = response.json()["matches"]
    assert match["label"] == "-25.57758, -49.39539"
    assert match["lat"] == pytest.approx(-(25 + 34 / 60 + 39.3 / 3600))
    assert match["lng"] == pytest.approx(-(49 + 23 / 60 + 43.4 / 3600))


@pytest.mark.parametrize(
    "text",
    [
        "25°34'39.3\"S",  # one half of a pair
        "25°34'39.3\"S 49°23'43.4\"N",  # two latitudes
        "25°75'39.3\"S 49°23'43.4\"W",  # minutes beyond 59
        "95°34'39.3\"S 49°23'43.4\"W",  # latitude beyond the poles
        "25°34'39.3\" 49°23'43.4\"",  # no hemisphere
    ],
)
def test_address_search_still_looks_up_unusable_degrees_text(
    tmp_path, monkeypatch, text
):
    asked = []

    def fetch(url, params):
        asked.append(params["q"])
        return {"features": []}

    monkeypatch.setattr("motor_lab.map_import.places.fetch_json", fetch)
    with TestClient(create_app(tmp_path)) as client:
        response = client.post("/api/routes/search", json={"query": text})
    assert response.json()["matches"] == []
    assert asked == [text]
