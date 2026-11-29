from itertools import product
from types import SimpleNamespace

import numpy as np
import pytest

from motolab.signal_policy import Signal, SignalPolicy, price_policy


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
    signals = [Signal(1, 3, 0.25, 1, 0, 1, False), Signal(2, 4, 0.75, 1, 0, 1, False)]
    policy = SignalPolicy(edges, 2, 1, sink, np.array([True, False]), None, signals)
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
    for case in outcomes:
        mask = int(case[0]) + 2 * int(case[1])
        path = policy.follow(decisions, mask)
        assert path is not None
        assert all(
            not closed or edges.heads[path[signal.station - 1]] % 2 == 0
            for signal, closed in zip(signals, case)
        )

    full_info = [
        Signal(0, s.station, s.probability, s.wait_s, s.fuel_kg, s.cost, s.engine_off)
        for s in signals
    ]
    full, _ = SignalPolicy(
        edges, 2, 1, sink, np.array([True, False]), None, full_info
    ).backward()
    assert full[0] <= totals[0]


def test_time_limit_and_goal_price_expected_time():
    edges = SimpleNamespace(
        tails=np.array([0, 0, 2, 3, 4]),
        heads=np.array([2, 3, 4, 4, 6]),
        costs=np.array([0, 1, 0, 0, 0]),
        time_s=np.array([20, 2, 1, 1, 0]),
        fuel_kg=np.zeros(5),
    )
    signals = [Signal(1, 2, 0.25, 40, 0, 2, False)]
    policy = SignalPolicy(edges, 2, 0, 6, np.array([True, False]), None, signals)
    for limit, goal in ((22, None), (float("inf"), 15)):
        selected, _ = price_policy(policy, limit, float("inf"), goal)
        assert selected is not None
        score, expected_time, _, decisions, _, _ = selected
        assert expected_time == pytest.approx(13)
        assert score == pytest.approx(1.5)
        closed_path = policy.follow(decisions, 1)
        assert edges.time_s[closed_path].sum() + 40 == 43
