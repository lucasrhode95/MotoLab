"""Progress reporting contract for solver runs. See docs/simulation.md."""

import threading
import time

import pytest
from fastapi.testclient import TestClient

from motolab import storage
from motolab.api import create_app
from motolab.domain import Route, Settings
from motolab.optimizer import solve
from motolab.storage import BUILTIN, Store

MAX_CALLS_PER_STAGE = 250


@pytest.fixture(scope="module")
def vehicle(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto")).vehicle(BUILTIN)


def short_route(**extra):
    return Route.model_validate(
        {"schema_version": 1, "name": "Flat", "length_m": 300, **extra}
    )


def signal_route():
    return short_route(
        length_m=500,
        events=[
            {
                "distance_m": 250,
                "kind": "traffic_light",
                "mode": "probabilistic",
                "probability_closed": 0.25,
                "wait_s": 10,
                "source": "test",
            }
        ],
    )


def recorded(route, vehicle, **settings):
    events = []
    result = solve(
        route,
        vehicle,
        Settings(use_speed_targets=False, **settings),
        progress=lambda stage, done, total: events.append((stage, done, total)),
    )
    assert result["feasible"], result.get("reason")
    return result, events


def check_contract(events):
    """Shape rules every stage must follow; returns stages in first-seen order."""
    assert events
    totals, last_done, calls = {}, {}, {}
    for stage, done, total in events:
        assert isinstance(stage, str) and type(done) is int and type(total) is int
        assert total >= 1 and 0 <= done <= total, (stage, done, total)
        assert totals.setdefault(stage, total) == total, f"{stage} total changed"
        assert done >= last_done.get(stage, 0), f"{stage} went backwards"
        last_done[stage] = done
        calls[stage] = calls.get(stage, 0) + 1
    for stage in totals:
        assert last_done[stage] == totals[stage], f"{stage} never reached its total"
        assert calls[stage] <= MAX_CALLS_PER_STAGE, f"{stage} reports too often"
    return list(dict.fromkeys(stage for stage, _, _ in events))


def test_plain_solve_reports_graph_then_path(vehicle):
    _, events = recorded(short_route(), vehicle)
    stages = check_contract(events)
    assert "graph" in stages and "path" in stages
    assert stages.index("graph") < stages.index("path")
    graph = [e for e in events if e[0] == "graph"]
    assert graph[-1][2] > 10  # real interval counts, not a placeholder total of 1


def test_signal_solve_reports_graph_then_policy(vehicle):
    _, events = recorded(
        signal_route(), vehicle, finish="rolling", event_visibility_m=500
    )
    stages = check_contract(events)
    assert stages.index("graph") < stages.index("policy")
    assert "path" not in stages


def test_continuous_refinement_reports_its_stage(vehicle):
    _, events = recorded(
        short_route(), vehicle, continuous_speeds="on", finish="rolling"
    )
    stages = check_contract(events)
    assert stages.index("path") < stages.index("refine")


def test_progress_does_not_change_the_plan(vehicle):
    settings = Settings(use_speed_targets=False)
    route = short_route()
    plain = solve(route, vehicle, settings)
    watched = solve(route, vehicle, settings, progress=lambda *_: None)
    assert watched["summary"] == plain["summary"]
    assert watched["plan"] == plain["plan"]


def test_a_progress_callback_can_stop_the_solve(vehicle):
    class Stop(Exception):
        pass

    def stop(stage, done, total):
        raise Stop

    with pytest.raises(Stop):
        solve(short_route(), vehicle, Settings(use_speed_targets=False), progress=stop)


def fake_compute(gate, calls):
    def compute(request, progress=None):
        for done in calls:
            progress("graph", done, calls[-1])
        gate.wait(10)
        return {"feasible": True, "reason": None}

    return compute


def start_run(api):
    project = api.post("/api/projects", json={"name": "Bench"}).json()
    path = f"/api/projects/{project['id']}"
    draft = api.get(path).json()["draft"]
    draft["settings"]["initial_fuel_l"] = None
    run = api.post(f"{path}/runs", json=draft)
    assert run.status_code == 202, run.text
    return f"{path}/runs/{run.json()['id']}"


def test_running_status_carries_progress_and_clears_when_done(tmp_path, monkeypatch):
    gate = threading.Event()
    monkeypatch.setattr(storage, "compute", fake_compute(gate, [1, 4]))
    with TestClient(create_app(tmp_path)) as api:
        run = start_run(api)
        seen = None
        for _ in range(200):
            status = api.get(run).json()["status"]
            if status.get("progress"):
                seen = status
                break
            time.sleep(0.05)
        gate.set()
        assert seen is not None, "no progress appeared in the run status"
        assert seen["status"] == "running"
        assert seen["progress"] == {"stage": "graph", "done": 4, "total": 4}
        for _ in range(200):
            status = api.get(run).json()["status"]
            if status["status"] not in ("queued", "running"):
                break
            time.sleep(0.05)
        assert status["status"] == "completed"
        assert status.get("progress") is None


def test_progress_writes_are_throttled_but_end_exactly(tmp_path, monkeypatch):
    writes = []
    original = storage.atomic_json

    def spy(path, data):
        if path.name == "status.json" and data.get("progress"):
            writes.append(dict(data["progress"]))
        return original(path, data)

    monkeypatch.setattr(storage, "atomic_json", spy)
    gate = threading.Event()
    gate.set()
    calls = list(range(1, 5001))
    monkeypatch.setattr(storage, "compute", fake_compute(gate, calls))
    with TestClient(create_app(tmp_path)) as api:
        run = start_run(api)
        for _ in range(200):
            if api.get(run).json()["status"]["status"] == "completed":
                break
            time.sleep(0.05)
    assert 1 <= len(writes) < 100, len(writes)
    assert writes[-1] == {"stage": "graph", "done": 5000, "total": 5000}


def test_a_failing_run_clears_progress(tmp_path, monkeypatch):
    def broken(request, progress=None):
        progress("graph", 1, 2)
        raise RuntimeError("boom")

    monkeypatch.setattr(storage, "compute", broken)
    with TestClient(create_app(tmp_path)) as api:
        run = start_run(api)
        for _ in range(200):
            status = api.get(run).json()["status"]
            if status["status"] not in ("queued", "running"):
                break
            time.sleep(0.05)
        assert status["status"] == "failed" and status["message"] == "boom"
        assert status.get("progress") is None
