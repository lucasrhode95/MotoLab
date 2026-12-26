"""Time stopped at events never counts against the riding time bound."""

import pytest
from routes import light, make_route, stop_sign

from motor_lab.planning.solve import solve
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN_VEHICLES, Store


@pytest.mark.parametrize("vehicle_id", BUILTIN_VEHICLES)
@pytest.mark.parametrize("kind", ["stop_sign", "traffic_light"])
def test_a_long_fixed_stop_on_a_short_route_is_feasible(tmp_path, vehicle_id, kind):
    # 300 m once allowed 240 s in all, so a 10 minute stop was "infeasible".
    route = make_route(
        300,
        events=[{"distance_m": 150, "kind": kind, "mode": "closed", "wait_s": 3600}],
    )
    result = solve(route, Store(tmp_path).vehicle(vehicle_id), Settings())
    assert result["feasible"], result.get("reason")
    assert result["summary"]["event_wait_s"] == 3600
    assert 3600 < result["summary"]["travel_time_s"] < 3700


def test_which_events_stop_the_vehicle():
    route = make_route(
        100,
        events=[
            stop_sign(20),
            light(40),
            light(60, mode="open"),
            light(80, mode="closed"),
        ],
    )
    assert [event.always_stops for event in route.events] == [True, False, False, True]
    assert [event.is_uncertain for event in route.events] == [
        False,
        True,
        False,
        False,
    ]
    assert [event.may_stop for event in route.events] == [True, True, False, True]
