from itertools import product
from math import prod
from types import SimpleNamespace

import numpy as np
import pytest

from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.lights.cycle import (
    AMBER,
    AMBER_GO,
    GREEN,
    RED,
    Clock,
    Cycle,
    advance,
    amber_decision,
)
from motor_lab.planning.lights.kernel import NO_HANDOVER, Clocks, relax
from motor_lab.planning.lights.policy import CyclePolicy, TimedSignal, choose_cycles
from motor_lab.planning.lights.pricing import PolicyGraph, Signal
from motor_lab.planning.replay import replay_draw
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import BUILTIN, Store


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


@pytest.mark.parametrize("countdown", [False, True])
def test_compiled_clocks_match_an_enumeration_of_every_outcome(countdown):
    # Two lights with their own cycles, over edges that end between two ticks.
    cycles = [Cycle((3, 2, 4), 1, countdown), Cycle((5, 1, 2), 1, countdown)]
    lights = [tuple(cycle.observations()) for cycle in cycles]
    distances, length, braking = (40.0, 75.0), 30.0, 3.0
    shape = tuple(map(len, lights))
    rng = np.random.default_rng(4)
    onward = rng.uniform(1, 9, (2, 4, prod(shape)))
    clocks = Clocks(
        np.array(
            [
                (inner, len(states), *cycle.ticks, int(not countdown))
                for inner, states, cycle in zip((shape[1], 1), lights, cycles)
            ]
        ),
        np.array([(d, cycle.seconds[AMBER]) for d, cycle in zip(distances, cycles)]),
    )

    def moves(light: int, state: Clock, ticks: int, v0: float, v1: float) -> list:
        """Next states with their chances; None where no action is legal."""
        result = []
        for branch in advance(cycles[light], state, ticks):
            after, going = branch.clock, False
            legal = not (state.colour == AMBER_GO and branch.changes)
            for offset, colour in branch.changes:
                if colour == AMBER:
                    speed = v0 + (v1 - v0) * offset / ticks
                    covered = length * offset / ticks * (v0 + speed) / (v0 + v1)
                    going, safe = amber_decision(
                        distances[light] - covered,
                        speed,
                        cycles[light].seconds[AMBER],
                        braking,
                    )
                    legal &= bool(safe)
                elif colour == RED:
                    legal &= not going
                    going = False
            if after.colour == AMBER and branch.changes and going:
                after = Clock(AMBER_GO, after.remaining, True)
            where = lights[light].index(after) if legal else None
            result.append((where, branch.probability))
        return result

    illegal = 0
    for v0, v1 in ((2.0, 4.0), (9.0, 11.0), (15.0, 13.0)):
        for ticks, fraction in ((0, 0.4), (1, 0.0), (3, 0.25), (12, 0.6)):
            best = np.zeros((2, 4, prod(shape)))
            best[:, 0] = np.inf
            chosen = np.full((2, prod(shape)), -1, dtype=np.int32)
            relax(
                np.zeros(1, dtype=np.int32),
                np.array([1]),
                np.array([0]),
                np.array([0, 1]),
                np.array([ticks], dtype=np.int32),
                np.array([fraction]),
                np.array([0.5]),
                np.array([7.0]),
                np.array([0.1]),
                onward,
                best,
                chosen,
                np.array([v0, v1]),
                length,
                braking,
                clocks,
                NO_HANDOVER,
            )
            for row, states in enumerate(product(*lights)):
                expected = np.array([0.5, 7.0, 0.1, 0.0])
                worst, legal = 0.0, True
                for extra, share in ((0, 1 - fraction), (1, fraction)):
                    if not share:
                        continue
                    options = [
                        moves(i, state, ticks + extra, v0, v1)
                        for i, state in enumerate(states)
                    ]
                    for (a, first), (b, second) in product(*options):
                        if a is None or b is None:
                            legal = False
                            continue
                        values = onward[1, :, a * shape[1] + b]
                        expected[:3] += share * first * second * values[:3]
                        worst = max(worst, values[3])
                expected[3] = 0.1 + worst
                assert (chosen[0, row] == 0) == legal
                if legal:
                    assert best[0, :, row] == pytest.approx(expected)
                illegal += not legal
    assert illegal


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
    traces = [replay_draw(result, i, route, vehicle, settings, curve) for i in range(8)]
    assert [trace["signal_seed"] for trace in traces] == list(range(8))
    subset = replay_draw(result, 2, route, vehicle, settings, curve, draws=3)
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
    signals = [Signal(0, 2, 0.5, 2), Signal(1, 4, 0.5, 2)]
    timed = [
        TimedSignal(s, Cycle((3, 1, 3), 1, False), 0, 0, float("inf"), 1, 0)
        for s in signals
    ]
    bounded = choose_cycles(timed, 32)
    assert bounded[0].cycle is not None and bounded[1].cycle is None

    graph = PolicyGraph(edges, 1, 0, 5, np.array([True]))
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
