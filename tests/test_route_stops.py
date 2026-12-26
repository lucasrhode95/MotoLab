"""Intermediate stops: legs join into one route that halts at each stop."""

import numpy as np
import pytest
from fastapi.testclient import TestClient
from test_route_import import END, START, fake_provider
from test_speed_band import finished

from motor_lab import api as api_module
from motor_lab.api import create_app
from motor_lab.map_import import importer, osrm
from motor_lab.map_import.geometry import haversine
from motor_lab.map_import.importer import import_route
from motor_lab.map_import.osrm import join_legs, preview_route
from motor_lab.map_import.places import Stop
from motor_lab.map_import.web import ImportFailed
from motor_lab.planning.solve import solve
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, Store

# The fake road has 41 points 0.0005° apart. Stops sit on road points.
LONGITUDES = np.linspace(START.longitude, END.longitude, 41)
FIRST, SECOND = 12, 28
STOPS = (
    Stop(START.latitude, float(LONGITUDES[FIRST]), 90.0),
    Stop(START.latitude, float(LONGITUDES[SECOND]), 30.0),
)


def leg(nodes, distance, duration=None, speed=10.0):
    duration = duration or [d / speed for d in distance]
    return {
        "annotation": {
            "nodes": nodes,
            "distance": distance,
            "duration": duration,
            "speed": [speed] * len(distance),
        }
    }


def along_road(index):
    """Router distance from the start to the road point at ``index``."""
    steps = haversine(START.latitude, LONGITUDES[:-1], START.latitude, LONGITUDES[1:])
    return float(steps[:index].sum())


def multi_leg(base):
    """Answer router calls with one leg per requested stop, with node ids."""
    waypoints = []

    def fetch(url, params):
        reply = base(url, params)
        if "router" not in url:
            return reply
        waypoints.append(url.rsplit("/", 1)[1].count(";") + 1)
        route = reply["routes"][0]
        annotation = route["legs"][0]["annotation"]
        asked = [
            float(point.split(",")[0]) for point in url.rsplit("/", 1)[1].split(";")
        ]
        cuts = [int(np.argmin(abs(LONGITUDES - lon))) for lon in asked]
        route["legs"] = [
            {
                "annotation": {
                    "nodes": list(range(1000 + a, 1000 + b + 1)),
                    "distance": annotation["distance"][a:b],
                    "duration": annotation["duration"][a:b],
                    "speed": annotation["speed"][a:b],
                }
            }
            for a, b in zip(cuts, cuts[1:])
        ]
        return reply

    fetch.calls, fetch.waypoints = base.calls, waypoints
    return fetch


def lights(*indexes):
    nodes = [
        {"type": "node", "id": 1000 + i, "tags": {"highway": "traffic_signals"}}
        for i in indexes
    ]
    return lambda ids: {"elements": nodes}


def test_legs_that_share_a_segment_merge_it():
    first = leg([1, 2, 3], [10.0, 20.0], [1.0, 2.0])
    second = leg([2, 3, 4], [5.0, 30.0], [0.5, 3.0])
    joined = join_legs([first, second])
    assert joined["nodes"] == [1, 2, 3, 4]
    assert joined["distance"] == [10.0, 25.0, 30.0]
    assert joined["duration"] == [1.0, 2.5, 3.0]
    assert joined["speed"] == [10.0, 10.0, 10.0]


def test_legs_that_share_a_node_join_at_it():
    joined = join_legs([leg([1, 2, 3], [10.0, 20.0]), leg([3, 4, 5], [5.0, 30.0])])
    assert joined["nodes"] == [1, 2, 3, 4, 5]
    assert joined["distance"] == [10.0, 20.0, 5.0, 30.0]


def test_legs_with_no_shared_node_get_a_zero_length_bridge():
    joined = join_legs([leg([1, 2], [10.0]), leg([7, 8], [20.0])])
    assert joined["nodes"] == [1, 2, 7, 8]
    assert joined["distance"] == [10.0, 0.0, 20.0]
    assert joined["duration"][1] == 0.0


def test_many_legs_keep_their_total_and_the_node_count_rule():
    legs = [
        leg([1, 2, 3], [10.0, 20.0]),
        leg([2, 3, 4], [5.0, 30.0]),
        leg([4, 5, 6], [7.0, 8.0]),
    ]
    joined = join_legs(legs)
    assert len(joined["nodes"]) == len(joined["distance"]) + 1
    assert sum(joined["distance"]) == pytest.approx(10 + 20 + 5 + 30 + 7 + 8)
    assert sum(joined["duration"]) == pytest.approx(1 + 2 + 0.5 + 3 + 0.7 + 0.8)


def test_legs_without_node_ids_still_join():
    joined = join_legs(
        [
            {"annotation": {"distance": [10.0], "duration": [1.0], "speed": [10.0]}},
            {"annotation": {"distance": [20.0], "duration": [2.0], "speed": [10.0]}},
        ]
    )
    assert "nodes" not in joined
    assert joined["distance"] == [10.0, 20.0]


def test_stops_become_halting_events_at_the_leg_boundaries():
    fetch = multi_leg(fake_provider())
    route, raw = import_route(
        START,
        END,
        stops=STOPS,
        fetch=fetch,
        overpass_provider=lights(),
    )
    assert fetch.waypoints == [4]
    plain, _ = import_route(START, END, fetch=fake_provider())
    assert route.length_m == pytest.approx(plain.length_m)
    first, second = route.events
    assert (first.kind, first.wait_s, first.source) == ("stop_sign", 90.0, "stop 1")
    assert (second.kind, second.wait_s, second.source) == ("stop_sign", 30.0, "stop 2")
    assert first.distance_m == pytest.approx(along_road(FIRST), abs=0.01)
    assert second.distance_m == pytest.approx(along_road(SECOND), abs=0.01)
    assert raw["request"]["stops"] == [
        [STOPS[0].latitude, STOPS[0].longitude, 90.0],
        [STOPS[1].latitude, STOPS[1].longitude, 30.0],
    ]
    assert [(w.distance_m, w.wait_s) for w in route.waypoints] == [
        (first.distance_m, 90.0),
        (second.distance_m, 30.0),
    ]


def test_a_zero_wait_stop_passes_through():
    through = Stop(START.latitude, float(LONGITUDES[FIRST]), 0.0)
    fetch = multi_leg(fake_provider())
    route, _ = import_route(
        START,
        END,
        stops=(through,),
        fetch=fetch,
        overpass_provider=lights(FIRST),
    )
    # The router still goes through it, but nothing halts the trip there,
    # and a traffic light at the same spot stays.
    assert fetch.waypoints == [3]
    assert [(event.kind, event.source) for event in route.events] == [
        ("traffic_light", f"osm-node:{1000 + FIRST}"),
    ]
    assert [w.wait_s for w in route.waypoints] == [0.0]
    assert route.waypoints[0].distance_m == pytest.approx(along_road(FIRST), abs=0.01)


def test_a_signal_beside_a_stop_gives_way_to_the_stop():
    route, _ = import_route(
        START,
        END,
        stops=STOPS[:1],
        fetch=multi_leg(fake_provider()),
        overpass_provider=lights(FIRST, FIRST + 12),
    )
    assert [(event.kind, event.source) for event in route.events] == [
        ("stop_sign", "stop 1"),
        ("traffic_light", f"osm-node:{1000 + FIRST + 12}"),
    ]


@pytest.mark.parametrize(
    "stops",
    [
        (STOPS[0], STOPS[0]),
        (Stop(START.latitude, float(LONGITUDES[0]), 10.0),),
        (Stop(START.latitude, float(LONGITUDES[-1]), 10.0),),
    ],
)
def test_stops_need_room_from_each_other_and_from_the_ends(stops):
    with pytest.raises(ImportFailed, match="20 m"):
        import_route(
            START,
            END,
            stops=stops,
            fetch=multi_leg(fake_provider()),
            overpass_provider=lights(),
        )


def test_the_preview_goes_through_the_stops_and_matches_the_import(monkeypatch):
    fake = multi_leg(fake_provider())
    for module in (importer, osrm):
        monkeypatch.setattr(module, "fetch_json", fake)
    osrm.requested_path.cache_clear()
    try:
        preview = preview_route(START, END, STOPS)
        assert fake.waypoints == [4]
        route, _ = import_route(
            START, END, stops=STOPS, fetch=fake, overpass_provider=lights()
        )
        assert route.track == preview
        # The import reuses the preview's road path.
        assert fake.waypoints == [4]
    finally:
        osrm.requested_path.cache_clear()


def test_the_planned_trip_halts_at_each_stop_for_its_wait(tmp_path):
    route, _ = import_route(
        START,
        END,
        stops=STOPS,
        fetch=multi_leg(fake_provider()),
        overpass_provider=lights(),
    )
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    result = solve(route, vehicle, Settings())
    assert result["feasible"], result.get("reason")
    summary = result["summary"]
    assert summary["event_stops"] == 2
    assert summary["event_wait_s"] == pytest.approx(120.0)
    stopped = [
        sample
        for sample in result["telemetry"]
        if sample["speed_mps"] < 0.05 and 0 < sample["distance_m"] < route.length_m - 1
    ]
    for stop in route.events:
        assert any(abs(s["distance_m"] - stop.distance_m) < 1.0 for s in stopped)


def test_the_import_endpoint_passes_the_stops_on(tmp_path, monkeypatch):
    seen = []

    def fake_import(start, end, **options):
        seen.append(options["stops"])
        return import_route(start, end, fetch=fake_provider())

    monkeypatch.setattr(api_module, "import_route", fake_import)
    body = {
        "start": {"latitude": START.latitude, "longitude": START.longitude},
        "end": {"latitude": END.latitude, "longitude": END.longitude},
    }
    stop = {"latitude": START.latitude, "longitude": float(LONGITUDES[FIRST])}
    with TestClient(create_app(tmp_path)) as api:
        for extra in (
            {"stops": [{**stop, "wait_s": 45}, stop]},
            {},
        ):
            reply = api.post("/api/routes/imports", json={**body, **extra})
            assert reply.status_code == 202, reply.text
            assert finished(api, reply.json()["id"])["status"] == "completed"
        assert seen == [
            (
                Stop(stop["latitude"], stop["longitude"], 45.0),
                Stop(stop["latitude"], stop["longitude"], 60.0),
            ),
            (),
        ]
        for bad in (
            {"stops": [{**stop, "wait_s": -1}]},
            {"stops": [{**stop, "wait_s": 3601}]},
            {"stops": [stop] * 11},
            {"stops": [{"latitude": 95, "longitude": 0}]},
        ):
            assert (
                api.post("/api/routes/imports", json={**body, **bad}).status_code == 422
            )
