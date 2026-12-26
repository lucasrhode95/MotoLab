"""Progress reporting contract for route imports, and the background import job."""

import threading
import time
from datetime import datetime, timezone
from io import BytesIO

from fastapi.testclient import TestClient
from test_route_import import END, START, fake_provider

from motor_lab import api as api_module
from motor_lab.api import create_app
from motor_lab.map_import import overpass
from motor_lab.map_import.importer import import_route
from motor_lab.map_import.web import ImportFailed

STEPS = ["route", "map", "elevation", "weather", "assemble"]


def with_node_ids(fetch):
    """The fake router lacks OSM node IDs, which the map step needs."""

    def wrapped(url, params):
        reply = fetch(url, params)
        if "router" in url:
            annotation = reply["routes"][0]["legs"][0]["annotation"]
            annotation["nodes"] = list(range(len(annotation["distance"]) + 1))
        return reply

    wrapped.calls = fetch.calls
    return wrapped


def test_import_reports_each_step_in_order_with_exact_batches(monkeypatch):
    # Dense elevation samples on a short route give several batches.
    monkeypatch.setattr("motor_lab.map_import.importer.ELEVATION_SPACING_M", 10.0)
    events = []
    fetch = with_node_ids(fake_provider())
    import_route(
        START,
        END,
        departure=datetime.now(timezone.utc),
        spacing_m=10,
        fetch=fetch,
        overpass_provider=lambda ids: {"elements": []},
        progress=lambda step, done=None, total=None, note=None: events.append(
            (step, done, total)
        ),
    )
    assert list(dict.fromkeys(step for step, _, _ in events)) == STEPS
    batches = len([url for url in fetch.calls if url.endswith("elevation")])
    assert batches >= 3
    elevation = [(done, total) for step, done, total in events if step == "elevation"]
    assert elevation[0] == (0, batches) and elevation[-1] == (batches, batches)
    assert [done for done, _ in elevation] == sorted(done for done, _ in elevation)
    chunks = [(done, total) for step, done, total in events if step == "map"]
    assert chunks[0] == (0, 1) and chunks[-1] == (1, 1)
    # Steps run strictly one after another.
    order = [step for step, _, _ in events]
    assert order == sorted(order, key=STEPS.index)


def test_import_without_departure_never_reports_weather():
    events = []
    import_route(
        START,
        END,
        fetch=fake_provider(),
        progress=lambda step, done=None, total=None, note=None: events.append(step),
    )
    assert "weather" not in events and "assemble" in events


def test_import_does_not_need_a_progress_callback():
    route, _ = import_route(START, END, fetch=fake_provider(), progress=None)
    assert route.length_m > 0


def test_overpass_reports_the_mirror_retry(monkeypatch):
    notes = []

    def open_request(request, timeout):
        if request.full_url == overpass.OVERPASS_SERVERS[0][0]:
            raise ConnectionResetError("first attempt")
        return BytesIO(b'{"elements":[]}')

    monkeypatch.setattr(overpass, "urlopen", open_request)
    assert overpass.fetch_overpass([42], notify=notes.append) == {"elements": []}
    assert len(notes) == 1 and "mirror" in notes[0].lower()


BODY = {
    "start": {"latitude": START.latitude, "longitude": START.longitude},
    "end": {"latitude": END.latitude, "longitude": END.longitude},
}


def poll_import(api, job):
    for _ in range(200):
        reply = api.get(f"/api/routes/imports/{job}")
        assert reply.status_code == 200
        if reply.json()["status"] != "running":
            return reply.json()
        time.sleep(0.05)
    raise AssertionError("The import job never finished")


def test_import_job_reports_steps_and_returns_the_route(tmp_path, monkeypatch):
    gate = threading.Event()

    def fake_import(start, end, *, progress=None, **_options):
        progress("route")
        progress("map", 0, 1)
        progress("map", 1, 1)
        progress("elevation", 0, 2)
        progress("elevation", 1, 2, note="waiting for server")
        gate.wait(10)
        progress("elevation", 2, 2)
        route, raw = import_route(start, end, fetch=fake_provider())
        return route, {**raw, "event_import_warning": "warn"}

    monkeypatch.setattr(api_module, "import_route", fake_import)
    with TestClient(create_app(tmp_path)) as api:
        started = api.post("/api/routes/imports", json=BODY)
        assert started.status_code == 202, started.text
        job = started.json()["id"]
        running, elevation = None, None
        for _ in range(200):
            running = api.get(f"/api/routes/imports/{job}").json()
            elevation = next(s for s in running["steps"] if s["key"] == "elevation")
            if elevation["done"] == 1:
                break
            time.sleep(0.05)
        assert running["status"] == "running" and running["result"] is None
        assert [s["key"] for s in running["steps"]] == STEPS
        states = {s["key"]: s["state"] for s in running["steps"]}
        assert states["route"] == "done" and states["map"] == "done"
        assert states["elevation"] == "running" and states["assemble"] == "pending"
        assert states["weather"] == "skipped"  # no departure time was given
        assert elevation["total"] == 2 and elevation["note"] == "waiting for server"
        gate.set()
        done = poll_import(api, job)
        assert done["status"] == "completed" and done["error"] is None
        assert done["result"]["route"]["length_m"] > 0
        assert done["result"]["event_import_warning"] == "warn"
        assert (tmp_path / "imports" / done["result"]["import_id"]).is_dir()
        assert all(s["state"] in ("done", "skipped") for s in done["steps"])


def test_import_job_reports_a_provider_failure(tmp_path, monkeypatch):
    def failing(start, end, *, progress=None, **_options):
        progress("route")
        raise ImportFailed("OSRM found no route")

    monkeypatch.setattr(api_module, "import_route", failing)
    with TestClient(create_app(tmp_path)) as api:
        job = api.post("/api/routes/imports", json=BODY).json()["id"]
        done = poll_import(api, job)
        assert done["status"] == "failed" and done["result"] is None
        assert done["error"] == "OSRM found no route"
        failed = next(s for s in done["steps"] if s["key"] == "route")
        assert failed["state"] == "failed"
        assert api.get("/api/routes/imports/" + "0" * 32).status_code == 404
        # The blocking endpoint is gone.
        assert api.post("/api/routes/import", json=BODY).status_code in (404, 405)
