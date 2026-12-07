"""Synced traffic lights ("waves"): several lights share one cycle, offset by a speed."""

from types import SimpleNamespace

import numpy as np
import pytest
from pydantic import ValidationError

from motolab.cycle_policy import CyclePolicy, TimedSignal, choose_cycles
from motolab.domain import Route, Settings
from motolab.optimizer import solve
from motolab.signal_cycle import Cycle
from motolab.signal_policy import Signal, SignalPolicy
from motolab.storage import BUILTIN, Store, default_draft, simulated_route


def light(distance, **extra):
    return {"distance_m": distance, "kind": "traffic_light", **extra}


def wave(name="A", **extra):
    return {"name": name, "speed_mps": 12, **extra}


def route(events, waves=(), length=900):
    return {
        "schema_version": 1,
        "length_m": length,
        "points": [{"distance_m": 0, "max_speed_mps": 14}],
        "events": list(events),
        "waves": list(waves),
    }


# --- Route model -----------------------------------------------------------


def test_a_wave_and_its_lights_round_trip():
    data = route(
        [light(200, wave="A"), light(450, wave="A"), light(700)],
        [wave(open_s=20, amber_s=3, closed_s=20, countdown=True)],
    )
    parsed = Route.model_validate(data)
    assert parsed.waves[0].name == "A"
    assert parsed.waves[0].speed_mps == 12
    assert [event.wave for event in parsed.events] == ["A", "A", None]
    assert Route.model_validate(parsed.model_dump()) == parsed


def test_wave_timings_are_optional():
    parsed = Route.model_validate(
        route([light(200, wave="A"), light(450, wave="A")], [wave()])
    )
    assert parsed.waves[0].open_s is None
    assert parsed.waves[0].amber_s is None
    assert parsed.waves[0].closed_s is None
    assert parsed.waves[0].countdown is False


@pytest.mark.parametrize(
    ("events", "waves", "message"),
    [
        ([light(200, wave="B"), light(450, wave="B")], [wave("A")], "unknown wave"),
        ([light(200, wave="A"), light(450)], [wave("A")], "at least two"),
        (
            [light(200, wave="A"), light(450, wave="A")],
            [wave("A"), wave("A")],
            "unique",
        ),
        (
            [light(200, wave="A"), light(450, wave="A", open_s=30)],
            [wave("A")],
            "timings",
        ),
        (
            [light(200, wave="A", closed_s=30), light(450, wave="A")],
            [wave("A")],
            "timings",
        ),
        (
            [light(200, wave="A", amber_s=3), light(450, wave="A")],
            [wave("A")],
            "timings",
        ),
        (
            [light(200, wave="A", countdown=True), light(450, wave="A")],
            [wave("A")],
            "timings",
        ),
        (
            [light(200, wave="A", probability_closed=0.5), light(450, wave="A")],
            [wave("A")],
            "timings",
        ),
        (
            [light(200, wave="A", mode="open"), light(450, wave="A")],
            [wave("A")],
            "probabilistic",
        ),
        (
            [
                {"distance_m": 200, "kind": "stop_sign", "wave": "A"},
                light(450, wave="A"),
            ],
            [wave("A")],
            "traffic light",
        ),
        (
            [light(200, wave="A"), light(220, wave="A")],
            [wave("A")],
            "30 m",
        ),
    ],
)
def test_invalid_waves_are_refused(events, waves, message):
    with pytest.raises(ValidationError, match=message):
        Route.model_validate(route(events, waves))


def test_a_wave_needs_a_positive_speed():
    with pytest.raises(ValidationError, match="speed_mps"):
        Route.model_validate(
            route(
                [light(200, wave="A"), light(450, wave="A")],
                [wave(speed_mps=0)],
            )
        )


def test_switched_off_events_also_drop_the_waves():
    draft = default_draft()
    synced = Route.model_validate(
        route(
            [light(200, wave="A"), light(450, wave="A")],
            [wave()],
            length=draft.route.length_m,
        )
    )
    draft = draft.model_copy(update={"route": synced})
    assert [w.name for w in simulated_route(draft).waves] == ["A"]
    off = draft.model_copy(
        update={"settings": draft.settings.model_copy(update={"use_events": False})}
    )
    assert simulated_route(off).events == []
    assert simulated_route(off).waves == []


# --- Shared clock in the cycle policy ---------------------------------------


def chain():
    """Five one-second stages at standstill: light A at station 2, B at 4."""
    edges = SimpleNamespace(
        tails=np.arange(5),
        heads=np.arange(1, 6),
        costs=np.ones(5),
        time_s=np.ones(5),
        fuel_kg=np.zeros(5),
    )
    signals = [Signal(0, 2, 0.5, 2, 0, 2, False), Signal(1, 4, 0.5, 2, 0, 2, False)]
    graph = SignalPolicy(edges, 1, 0, 5, np.array([True]), None, signals)
    return graph, signals


def test_a_light_that_follows_shows_the_leaders_colour_after_the_lag():
    # The rider needs 2 s from A to B and B lags A by exactly 2 s, so B always
    # shows the colour A had when the rider left it: green.
    graph, signals = chain()
    cycle = Cycle((3, 1, 3), 1, False)
    timed = [
        TimedSignal(signals[0], cycle, 0, 0, float("inf"), 1, 0),
        TimedSignal(signals[1], cycle, 0, 0, float("inf"), 1, 0, follows=0, lag_s=2),
    ]
    policy = CyclePolicy(graph, np.arange(5), np.array([0.0]), tuple(timed), 3, 1)
    values, decisions = policy.backward()
    rng = np.random.default_rng(7)
    durations = []
    for _ in range(1000):
        _, waits, timeline = policy.follow(decisions, rng)
        assert all(stage == 2 for stage, *_ in waits)
        assert timeline[1]["arrival_colour"] == "green"
        durations.append(5 + sum(wait[1] for wait in waits))
    assert np.mean(durations) == pytest.approx(values[1], rel=0.02)


def test_an_independent_second_light_still_stops_the_rider_sometimes():
    graph, signals = chain()
    cycle = Cycle((3, 1, 3), 1, False)
    timed = [TimedSignal(signal, cycle, 0, 0, float("inf"), 1, 0) for signal in signals]
    policy = CyclePolicy(graph, np.arange(5), np.array([0.0]), tuple(timed), 3, 1)
    _, decisions = policy.backward()
    rng = np.random.default_rng(7)
    stops = [
        any(stage == 4 for stage, *_ in policy.follow(decisions, rng)[1])
        for _ in range(200)
    ]
    assert any(stops)


def test_the_budget_downgrades_a_whole_wave_together():
    cycle = Cycle((3, 1, 3), 1, False)
    a = TimedSignal(Signal(0, 2, 0.5, 2, 0, 2, False), cycle, 0, 0, 1, 1, 0)
    c = TimedSignal(Signal(4, 5, 0.5, 2, 0, 2, False), cycle, 0, 0, 1, 1, 0)
    b = TimedSignal(
        Signal(5, 6, 0.5, 2, 0, 2, False), cycle, 0, 0, 1, 1, 0, follows=0, lag_s=4
    )
    # B follows A, so its clock window runs from A's station (2) to its own
    # (6) and overlaps C's. The budget cannot keep B, so A goes binary too.
    selected = choose_cycles((a, c, b), 32)
    assert selected[0].cycle is None
    assert selected[2].cycle is None
    assert selected[1].cycle is not None
    assert selected[2].follows is None


# --- End to end -------------------------------------------------------------


def test_a_green_wave_beats_the_same_lights_out_of_sync(tmp_path):
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    timings = {"open_s": 20, "amber_s": 3, "closed_s": 20}
    settings = Settings(speed_step_mps=1, signal_draws=500, event_visibility_m=60)
    loose = Route.model_validate(route([light(d, **timings) for d in (200, 450, 700)]))
    synced = Route.model_validate(
        route(
            [light(d, wave="A") for d in (200, 450, 700)],
            [wave(**timings)],
        )
    )
    apart = solve(loose, vehicle, settings)
    together = solve(synced, vehicle, settings)
    assert apart["feasible"] and together["feasible"], together.get("reason")
    assert (
        together["expected"]["travel_time_s"] < apart["expected"]["travel_time_s"] - 5
    )


def test_a_wave_member_swallowed_by_a_nearby_light_is_refused(tmp_path):
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    synced = Route.model_validate(
        route([light(180), light(200, wave="A"), light(450, wave="A")], [wave()])
    )
    with pytest.raises(ValueError, match="within 30 m"):
        solve(synced, vehicle, Settings(speed_step_mps=1, event_visibility_m=60))
