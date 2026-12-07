from types import SimpleNamespace

import numpy as np
import pytest

from motolab.cycle_kernel import clock_kernel
from motolab.cycle_policy import CyclePolicy, TimedSignal, choose_cycles
from motolab.domain import Route, Settings
from motolab.optimizer import replay_cycle_draw, solve
from motolab.physics import estimate_curve
from motolab.signal_cycle import (
    AMBER,
    AMBER_GO,
    GREEN,
    RED,
    Clock,
    Cycle,
    advance,
    amber_decision,
)
from motolab.signal_policy import Signal, SignalPolicy
from motolab.storage import BUILTIN, Store


def test_uniform_remaining_time_and_known_phase():
    cycle = Cycle((10, 3, 4), 1, False)
    seen = dict(cycle.initial())
    assert seen[Clock(GREEN, 10, False)] == pytest.approx(10 / 17)
    remained, *changed = advance(cycle, Clock(GREEN, 10, False), 3)
    assert remained.clock == Clock(GREEN, 7, False)
    assert remained.probability == pytest.approx(0.7)
    assert sum(branch.probability for branch in changed) == pytest.approx(0.3)
    after = advance(cycle, Clock(AMBER, 1, True), 2)
    assert after[0].clock == Clock(RED, 3, True)
    assert after[0].changes == ((1, RED),)
    assert cycle.waits(Clock(RED, 2, False)) == (0.5, 1.5)


def test_dilemma_zone():
    assert amber_decision(20, 10, 3, 3) == (False, True)
    assert amber_decision(8, 10, 3, 3) == (True, True)
    assert amber_decision(15, 12, 1, 3) == (False, False)


def test_countdown_reveals_both_phase_and_time():
    cycle = Cycle((10, 3, 4), 1, True)
    revealed = dict(cycle.initial())
    assert len(revealed) == 17
    assert all(state.known for state in revealed)
    assert all(weight == pytest.approx(1 / 17) for weight in revealed.values())


def test_compiled_clock_matches_reference_across_full_cycles():
    cycle = Cycle((3, 1, 4), 1, False)
    states = tuple(cycle.observations())
    stride = 13
    starts, outcomes, weights, onsets, onset_start = clock_kernel(cycle, stride - 1)
    for index, state in enumerate(states):
        for elapsed in range(stride):
            at = index * stride + elapsed
            branches = advance(cycle, state, elapsed)
            assert starts[at + 1] - starts[at] == len(branches)
            for row, branch in enumerate(branches, starts[at]):
                assert weights[row] == branch.probability
                if state.colour == AMBER_GO and branch.changes:
                    assert outcomes[row].tolist() == [-1, -1]
                    continue
                assert states[outcomes[row, 0]] == branch.clock
                expected = [
                    [offset, int(offset + cycle.ticks[AMBER] <= elapsed)]
                    for offset, colour in branch.changes
                    if colour == AMBER
                ]
                assert (
                    onsets[onset_start[row] : onset_start[row + 1]].tolist() == expected
                )


def test_cycle_replay_calibration_and_red_to_green(tmp_path):
    vehicle = Store(tmp_path).vehicle(BUILTIN)
    route = Route.model_validate(
        {
            "schema_version": 1,
            "length_m": 200,
            "events": [
                {
                    "distance_m": 100,
                    "kind": "traffic_light",
                    "cycle_s": 30,
                    "green_share": 0.5,
                    "amber_s": 3,
                },
            ],
        }
    )
    settings = Settings(speed_step_mps=1, signal_draws=2000, event_visibility_m=60)
    result = solve(route, vehicle, settings)
    assert result["feasible"], result.get("reason")
    binary = solve(
        route, vehicle, settings.model_copy(update={"signal_state_limit": 16})
    )
    assert result["expected"]["score"] < binary["expected"]["score"]
    for key, value in result["signal_spread"]["mean"].items():
        assert value == pytest.approx(result["expected"][key], rel=0.01)
    curve = estimate_curve(vehicle.engine)
    traces = [
        replay_cycle_draw(result, i, route, vehicle, settings, curve) for i in range(8)
    ]
    assert [trace["signal_seed"] for trace in traces] == list(range(8))
    subset = replay_cycle_draw(result, 2, route, vehicle, settings, curve, draws=3)
    assert subset["signal_seed"] == 2
    assert subset["signal_spread"]["draws"] == 3
    assert subset["signal_spread"]["mean"]["travel_time_s"] == pytest.approx(
        sum(trace["summary"]["travel_time_s"] for trace in traces[2:5]) / 3
    )
    for trace in traces:
        assert abs(trace["summary"]["energy_residual_j"]) <= 1e-6
        signal = trace["signal_timeline"][0]
        if signal["arrival_colour"] == "red":
            assert signal["departure_s"] > signal["arrival_s"]
            assert signal["changes"][-1] == [signal["departure_s"], "green"]
    # At least one stored ride sees red and reaches the line after it clears.
    assert any(
        signal["changes"][0][1] == "red" and signal["arrival_colour"] == "green"
        for trace in traces
        for signal in trace["signal_timeline"]
    )


def test_overlapping_clocks_advance_during_waits_and_budget_downgrades_farther_light():
    edges = SimpleNamespace(
        tails=np.arange(5),
        heads=np.arange(1, 6),
        costs=np.ones(5),
        time_s=np.ones(5),
        fuel_kg=np.zeros(5),
    )
    signals = [Signal(0, 2, 0.5, 2, 0, 2, False), Signal(1, 4, 0.5, 2, 0, 2, False)]
    timed = [
        TimedSignal(s, Cycle((3, 1, 3), 1, False), 0, 0, float("inf"), 1, 0)
        for s in signals
    ]
    bounded = choose_cycles(timed, 32)
    assert bounded[0].cycle is not None and bounded[1].cycle is None

    graph = SignalPolicy(edges, 1, 0, 5, np.array([True]), None, signals)
    policy = CyclePolicy(
        graph, np.arange(5), np.array([0.0]), choose_cycles(timed, 256), 3, 1
    )
    values, decisions = policy.backward()
    rng = np.random.default_rng(18)
    durations = []
    for _ in range(1000):
        _, waits, timeline = policy.follow(decisions, rng)
        durations.append(5 + sum(wait[1] for wait in waits))
        assert timeline[1]["changes"][0][0] == 1
        assert timeline[1]["arrival_s"] == pytest.approx(
            4 + sum(wait[1] for wait in waits if wait[0] == 2)
        )
    assert np.mean(durations) == pytest.approx(values[1], rel=0.02)
