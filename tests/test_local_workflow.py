import time
from threading import Event, Thread

import pytest
from fastapi.testclient import TestClient

from motor_lab.api import create_app
from motor_lab.planning.solve import MODEL_VERSION
from motor_lab.settings import Draft, Settings
from motor_lab.storage import Store, atomic_json, default_draft, read_json


def test_simulation_defaults_use_the_settings_schema(tmp_path):
    response = TestClient(create_app(tmp_path)).get("/api/settings/defaults")
    assert response.status_code == 200
    assert response.json() == Settings().model_dump(mode="json")


def wait_for_result(api, path):
    for _ in range(150):
        response = api.get(path)
        assert response.status_code == 200
        item = response.json()
        if item["status"]["status"] not in ("queued", "running"):
            return item
        time.sleep(0.05)
    raise AssertionError("Worker did not resolve the run")


def test_atomic_write_retries_when_windows_reader_holds_file(tmp_path, monkeypatch):
    from motor_lab import storage

    path = tmp_path / "status.json"
    atomic_json(path, {"status": "queued"})
    original = storage.os.replace
    attempts = 0

    def replace(src, dst):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            error = PermissionError("File is open")
            error.winerror = 5
            raise error
        return original(src, dst)

    monkeypatch.setattr(storage.os, "replace", replace)
    atomic_json(path, {"status": "running"})
    assert read_json(path) == {"status": "running"}
    assert attempts == 2


def test_project_run_profile_history_import_and_restart(tmp_path):
    app = create_app(tmp_path)
    with TestClient(app) as api:
        project = api.post("/api/projects", json={"name": "Bench"}).json()
        path = f"/api/projects/{project['id']}"
        assert api.get("/api/projects").json() == [project]
        assert api.get(path).json()["runs"] == []
        draft = api.get(path).json()["draft"]
        builtin = api.get("/api/vehicles").json()[0]["vehicle"]
        changed = {**builtin, "name": "Bench bike"}
        profile = api.post("/api/vehicles", json=changed)
        assert profile.status_code == 201
        profile_id = profile.json()["id"]
        assert (tmp_path / "vehicles" / f"{profile_id}.yaml").exists()
        draft["vehicle_id"] = profile_id
        draft["settings"]["objective"] = "economy"
        draft["settings"]["use_speed_targets"] = False
        draft["settings"]["initial_fuel_l"] = None
        draft["route"]["time_goal_s"] = 20
        draft["route"]["track"] = [[0, -23.0, -46.0], [1000, -23.0, -45.99]]
        status = api.post(f"{path}/runs", json=draft)
        assert status.status_code == 202, status.text
        run_path = f"{path}/runs/{status.json()['id']}"
        run = wait_for_result(api, run_path)
        assert run["status"]["status"] == "completed", run["status"]["message"]
        result = api.get(f"{run_path}/result").json()
        assert result["request"]["model_version"] == MODEL_VERSION
        assert result["goal"]["target_s"] == 20
        assert result["request"]["effective_settings"]["time_goal_s"] == 20
        assert result["request"]["effective_settings"]["initial_fuel_l"] is None
        assert result["request"]["effective_route"]["track"] == draft["route"]["track"]
        assert "speed_tracking" not in result
        assert api.get("/api/projects").json()[0]["vehicle_name"] == "Bench bike"
        assert result["summary"]["clutch_slip_s"] > 0
        assert result["summary"]["clutch_slip_j"] > 0
        assert result["solver"]["objective"] < result["solver"]["grid_objective"]
        assert result["summary"]["fuel_kg"] == pytest.approx(
            sum(step["fuel_kg"] for step in result["plan"])
        )
        route = api.get(f"{run_path}/route")
        assert route.json()["time_goal_s"] == 20
        assert (
            api.post("/api/routes/validate", json=route.json()).json() == route.json()
        )
        assert (
            api.post(
                "/api/routes/validate", json={**route.json(), "length_m": 0}
            ).status_code
            == 422
        )
        assert api.get(path).json()["draft_was_run"]
        assert api.post(f"{run_path}/vehicle").json()["id"] == profile_id
        draft["route"]["name"] = "Draft after first run"
        assert api.put(f"{path}/draft", json=draft).status_code == 200
        assert not api.get(path).json()["draft_was_run"]
        assert (
            api.put(
                f"/api/vehicles/{profile_id}", json={**changed, "name": "Later edit"}
            ).status_code
            == 200
        )
        other = api.post("/api/projects", json={"name": "Another project"}).json()
        assert (
            api.get(
                f"/api/projects/{other['id']}/runs/{status.json()['id']}"
            ).status_code
            == 404
        )

    with TestClient(create_app(tmp_path)) as api:
        assert api.get(path).json()["draft"]["route"]["name"] == "Draft after first run"
        assert api.get(f"{run_path}/result").json() == result
        assert api.get(run_path).json()["request"]["vehicle"]["name"] == "Bench bike"
        # The profile changed after the run, so its vehicle returns as a new one.
        # Asking again finds that one instead of saving another copy.
        restored = api.post(f"{run_path}/vehicle").json()
        assert restored["id"] != profile_id
        assert restored["vehicle"] == result["request"]["vehicle"]
        assert api.post(f"{run_path}/vehicle").json() == restored
        assert api.get(path).json()["draft"]["vehicle_id"] == profile_id
        assert api.get(f"{run_path}/result").json() == result

        request_path = (
            tmp_path
            / "projects"
            / project["id"]
            / "runs"
            / status.json()["id"]
            / "request.json"
        )
        atomic_json(
            request_path, {**result["request"], "model_version": "different-model"}
        )
        assert api.get(run_path).status_code == 422
        assert api.get(f"{run_path}/result").status_code == 422


def test_interrupted_and_infeasible_runs(tmp_path):
    store = Store(tmp_path)
    project = store.create_project("Recovery")["id"]
    draft = default_draft()
    original = store.submit(project, draft)
    api_path = f"/api/projects/{project}/runs"
    with TestClient(create_app(tmp_path)) as api:
        assert (
            api.get(f"{api_path}/{original['id']}").json()["status"]["status"]
            == "interrupted"
        )
        data = draft.model_dump()
        data["settings"]["initial_fuel_l"] = 1e-8
        assert Draft.model_validate(data).settings.initial_fuel_l == 1e-8
        response = api.post(api_path, json=data)
        path = f"{api_path}/{response.json()['id']}"
        assert wait_for_result(api, path)["status"]["status"] == "infeasible"
        result = api.get(f"{path}/result").json()
        assert not result["feasible"] and result["solver"]["status"] == "infeasible"
        assert api.get(f"{path}/route").status_code == 200


def test_deleting_a_project_archives_its_data(tmp_path):
    with TestClient(create_app(tmp_path)) as api:
        project = api.post("/api/projects", json={"name": "Archive me"}).json()
        path = f"/api/projects/{project['id']}"
        assert api.delete(path).status_code == 200
        assert api.get(path).status_code == 404
        assert api.get("/api/projects").json() == []
        assert (tmp_path / "deleted-projects" / project["id"] / "draft.json").is_file()


def test_switched_off_events_are_left_out_of_the_run(tmp_path):
    from motor_lab.route import RouteEvent
    from motor_lab.storage import BUILTIN, make_request, simulated_route

    draft = default_draft()
    light = RouteEvent(
        distance_m=500, kind="traffic_light", cycle_s=90, green_share=0.45
    )
    draft = draft.model_copy(
        update={"route": draft.route.model_copy(update={"events": [light]})}
    )
    assert simulated_route(draft).events == [light]
    off = draft.model_copy(
        update={"settings": draft.settings.model_copy(update={"use_events": False})}
    )
    assert simulated_route(off).events == []
    request = make_request(off, Store(tmp_path).vehicle(BUILTIN), "p", "r")
    assert request["effective_route"]["events"] == []
    # The draft keeps its events for when the switch is turned back on.
    assert [event["distance_m"] for event in request["draft"]["route"]["events"]] == [
        500
    ]


def test_status_reads_survive_concurrent_replacement(tmp_path):
    path, done, errors = tmp_path / "status.json", Event(), []
    atomic_json(path, {"n": 0})

    def poll():
        while not done.is_set():
            try:
                read_json(path)
            except PermissionError as error:
                errors.append(error)
            done.wait(0.001)

    readers = [Thread(target=poll, daemon=True) for _ in range(3)]
    for reader in readers:
        reader.start()
    try:
        for n in range(150):
            atomic_json(path, {"n": n})
    finally:
        done.set()
    for reader in readers:
        reader.join()
    assert not errors
    assert read_json(path) == {"n": 149}
