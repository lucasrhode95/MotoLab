from itertools import product
from types import SimpleNamespace

import numpy as np
import pytest

from motor_lab.planning.lights.policy import CyclePolicy, TimedSignal
from motor_lab.planning.lights.pricing import PolicyGraph, Signal, price_policy


def binary_policy(edges, source, sink, signals, second_cost=1.0):
    """The policy for lights that are simply red or green when first seen."""
    timed = [
        TimedSignal(signal, None, 0, 0, float("inf"), second_cost, 0)
        for signal in signals
    ]
    graph = PolicyGraph(edges, 2, source, sink, np.array([True, False]))
    return CyclePolicy(graph, np.arange(graph.count), np.array([0.0, 1.0]), timed, 3, 1)


def test_backward_policy_matches_brute_force_overlapping_lights():
    # State 0 is stopped, state 1 is moving. The first light is revealed
    # one station before the second, and both are known at the first stop.
    tails, heads, costs = [], [], []
    sink = 10
    for station in range(4):
        for current, following in product(range(2), repeat=2):
            tails.append(2 * station + current)
            heads.append(2 * (station + 1) + following)
            costs.append(2 * abs(current - following) + 1 - following)
    tails.extend((8, 9))
    heads.extend((sink, sink))
    costs.extend((0, 0))
    edges = SimpleNamespace(
        tails=np.array(tails),
        heads=np.array(heads),
        costs=np.array(costs),
        time_s=np.ones(len(tails)),
        fuel_kg=np.zeros(len(tails)),
    )
    signals = [Signal(1, 3, 0.25, 1), Signal(2, 4, 0.75, 1)]
    policy = binary_policy(edges, 1, sink, signals)
    totals, decisions = policy.backward()

    # Enumerate the prefix state for all outcomes, then the state at the
    # second reveal for each first-light outcome. Remaining states can differ.
    def path_cost(states, outcomes):
        if any(
            closed and states[signal.station]
            for signal, closed in zip(signals, outcomes)
        ):
            return float("inf")
        return sum(2 * abs(a - b) + 1 - b for a, b in zip(states, states[1:])) + sum(
            outcomes
        )

    outcomes = list(product(range(2), repeat=2))
    weights = [
        np.prod(
            [
                s.probability if closed else 1 - s.probability
                for s, closed in zip(signals, case)
            ]
        )
        for case in outcomes
    ]
    brute_force = min(
        sum(
            probability
            * min(
                path_cost((1, first, (second_open, second_closed)[case[0]], a, b), case)
                for a, b in product(range(2), repeat=2)
            )
            for probability, case in zip(weights, outcomes)
        )
        for first, second_open, second_closed in product(range(2), repeat=3)
    )
    assert totals[0] == pytest.approx(brute_force)
    rng, scores, stops = np.random.default_rng(3), [], set()
    for _ in range(4000):
        path, waits, _ = policy.follow(decisions, rng)
        scores.append(edges.costs[path].sum() + len(waits))
        stops.add(tuple(station for station, *_ in waits))
        assert all(edges.heads[path[station - 1]] % 2 == 0 for station, *_ in waits)
    assert np.mean(scores) == pytest.approx(brute_force, rel=0.03)
    assert stops == {(), (3,), (4,), (3, 4)}

    full_info = [Signal(0, s.station, s.probability, s.wait_s) for s in signals]
    full, _ = binary_policy(edges, 1, sink, full_info).backward()
    assert full[0] <= totals[0]


def test_time_limit_and_goal_price_expected_time():
    edges = SimpleNamespace(
        tails=np.array([0, 0, 2, 3, 4]),
        heads=np.array([2, 3, 4, 4, 6]),
        costs=np.array([0, 1, 0, 0, 0]),
        time_s=np.array([20, 2, 1, 1, 0]),
        fuel_kg=np.zeros(5),
    )
    signals = [Signal(1, 2, 0.25, 40)]
    policy = binary_policy(edges, 0, 6, signals, second_cost=0.05)
    for limit, goal in ((22, None), (float("inf"), 15)):
        selected, _ = price_policy(policy, limit, float("inf"), goal)
        assert selected is not None
        score, expected_time, _, decisions, _, _ = selected
        assert expected_time == pytest.approx(13)
        assert score == pytest.approx(1.5)
        rides = [policy.follow(decisions, np.random.default_rng(i)) for i in range(40)]
        closed = [(path, waits) for path, waits, _ in rides if waits]
        assert closed
        for path, waits in closed:
            assert edges.time_s[path].sum() + waits[0][1] == 43
