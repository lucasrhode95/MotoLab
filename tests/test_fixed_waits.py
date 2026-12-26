"""Time stopped at events never counts against the riding time bound."""

from threading import Event, Thread

import pytest

from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN_VEHICLES, Store, atomic_json, read_json


@pytest.mark.parametrize("vehicle_id", BUILTIN_VEHICLES)
@pytest.mark.parametrize("kind", ["stop_sign", "traffic_light"])
def test_a_long_fixed_stop_on_a_short_route_is_feasible(tmp_path, vehicle_id, kind):
    # 300 m once allowed 240 s in all, so a 10 minute stop was "infeasible".
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 300,
            "events": [
                {"distance_m": 150, "kind": kind, "mode": "closed", "wait_s": 3600}
            ],
        }
    )
    result = solve(route, Store(tmp_path).vehicle(vehicle_id), Settings())
    assert result["feasible"], result.get("reason")
    assert result["summary"]["event_wait_s"] == 3600
    assert 3600 < result["summary"]["travel_time_s"] < 3700


def test_which_events_stop_the_vehicle():
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 100,
            "events": [
                {"distance_m": 20, "kind": "stop_sign"},
                {"distance_m": 40, "kind": "traffic_light"},
                {"distance_m": 60, "kind": "traffic_light", "mode": "open"},
                {"distance_m": 80, "kind": "traffic_light", "mode": "closed"},
            ],
        }
    )
    assert [event.always_stops for event in route.events] == [True, False, False, True]
    assert [event.is_uncertain for event in route.events] == [
        False,
        True,
        False,
        False,
    ]
    assert [event.may_stop for event in route.events] == [True, True, False, True]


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
