"""Compiled single-clock Bellman update for the common non-overlapping window."""

from functools import lru_cache
from typing import Any

import numpy as np
from numba import get_num_threads, njit, prange, set_num_threads

from .signal_cycle import AMBER, AMBER_GO, Cycle

ClockKernel = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]


@lru_cache(maxsize=16)
def clock_kernel(cycle: Cycle, max_ticks: int) -> ClockKernel:
    states = tuple(cycle.observations())
    lookup = np.full((4, max(cycle.ticks) + 1, 2), -1, dtype=np.int32)
    for index, state in enumerate(states):
        lookup[state.colour, state.remaining, int(state.known)] = index
    selected = np.array(
        [(state.colour, state.remaining, int(state.known)) for state in states],
        dtype=np.int32,
    )
    return _pack_clock(selected, np.array(cycle.ticks), lookup, max_ticks)


@njit(cache=True)
def _pack_clock(
    states: np.ndarray, phases: np.ndarray, lookup: np.ndarray, max_ticks: int
) -> ClockKernel:
    stride = max_ticks + 1
    starts = np.empty(len(states) * stride + 1, dtype=np.int32)
    total = 0
    for i in range(len(states)):
        colour, left, known = states[i]
        for ticks in range(stride):
            starts[i * stride + ticks] = total
            total += 1 if known else min(left, ticks) + int(left > ticks)
    starts[-1] = total
    outcomes = np.empty((total, 2), dtype=np.int32)
    weights = np.empty(total)
    onsets = np.empty((total * (1 + max_ticks // phases.sum()), 2), dtype=np.int32)
    onset_start = np.empty(total + 1, dtype=np.int32)
    onset, row = 0, 0
    for i in range(len(states)):
        colour, left, known = states[i]
        phase = AMBER if colour == AMBER_GO else colour
        for ticks in range(stride):
            if left > ticks:
                same = lookup[colour, left - ticks, known]
                outcomes[row, 0] = same
                outcomes[row, 1] = same
                weights[row] = 1.0 if known else (left - ticks) / left
                onset_start[row] = onset
                row += 1
            for residual in range(left if known else 1, min(left, ticks) + 1):
                onset_start[row] = onset
                if colour == AMBER_GO:
                    outcomes[row, 0] = -1
                    outcomes[row, 1] = -1
                else:
                    next_phase = (phase + 1) % 3
                    offset = residual
                    while True:
                        end = offset + phases[next_phase]
                        if next_phase == AMBER:
                            onsets[onset, 0] = offset
                            onsets[onset, 1] = int(end <= ticks)
                            onset += 1
                        if end > ticks:
                            break
                        offset = end
                        next_phase = (next_phase + 1) % 3
                    after = lookup[next_phase, end - ticks, 1]
                    outcomes[row, 0] = after
                    outcomes[row, 1] = (
                        lookup[AMBER_GO, end - ticks, 1]
                        if next_phase == AMBER
                        else after
                    )
                weights[row] = 1.0 if known else 1.0 / left
                row += 1
    onset_start[-1] = onset
    return starts, outcomes, weights, onsets[:onset].copy(), onset_start


@njit(cache=True, parallel=True)
def _relax_clock(
    ids: np.ndarray,
    tails: np.ndarray,
    heads: np.ndarray,
    ticks: np.ndarray,
    fractions: np.ndarray,
    prices: np.ndarray,
    seconds: np.ndarray,
    fuel: np.ndarray,
    onward: np.ndarray,
    best: np.ndarray,
    choices: np.ndarray,
    speeds: np.ndarray,
    length: float,
    remaining: float,
    amber_s: float,
    braking: float,
    stride: int,
    kernel: ClockKernel,
) -> None:
    start, outcomes, weights, onsets, onset_start = kernel
    for state in prange(len(best)):
        for index in range(len(ids)):
            tail, head, edge = tails[index], heads[index], ids[index]
            value = prices[edge]
            if value >= best[state, 0, tail]:
                continue
            duration, mass, worst = seconds[edge], fuel[edge], 0.0
            safe = True
            for extra in range(2):
                probability = fractions[index] if extra else 1 - fractions[index]
                if probability <= 1e-10:
                    continue
                tick = ticks[index] + extra
                flat = state * stride + tick
                for option in range(start[flat], start[flat + 1]):
                    stop, go = outcomes[option]
                    if stop < 0:
                        safe = False
                        break
                    chosen = stop
                    for onset in range(onset_start[option], onset_start[option + 1]):
                        offset, expired = onsets[onset]
                        part = offset / tick
                        v0, v1 = speeds[tail], speeds[head]
                        speed = v0 + (v1 - v0) * part
                        distance = max(
                            0.0,
                            remaining
                            - length * part * (v0 + speed) / max(v0 + v1, 1e-9),
                        )
                        can_stop = speed * speed <= 2 * braking * distance + 1e-9
                        if not can_stop:
                            if expired or distance >= speed * amber_s - 1e-9:
                                safe = False
                                break
                            chosen = go
                    if not safe or not np.isfinite(onward[chosen, 0, head]):
                        safe = False
                        break
                    weight = probability * weights[option]
                    value += weight * onward[chosen, 0, head]
                    duration += weight * onward[chosen, 1, head]
                    mass += weight * onward[chosen, 2, head]
                    worst = max(worst, onward[chosen, 3, head])
                if not safe:
                    break
            if safe and value < best[state, 0, tail]:
                best[state, 0, tail] = value
                best[state, 1, tail] = duration
                best[state, 2, tail] = mass
                best[state, 3, tail] = worst + fuel[edge]
                choices[state, tail] = edge


def relax_clock(*args: Any) -> None:
    previous = get_num_threads()
    set_num_threads(min(previous, 4))
    try:
        _relax_clock(*args)
    finally:
        set_num_threads(previous)


@njit(cache=True)
def add_branch(
    values: np.ndarray,
    columns: np.ndarray,
    weight: float,
    allowed: np.ndarray,
    expected: np.ndarray,
    probability: np.ndarray,
) -> None:
    """Add one possible observation where its amber action is legal."""
    for i in range(len(columns)):
        if allowed[i]:
            column = columns[i]
            probability[i] += weight
            for total in range(3):
                expected[total, i] += weight * values[total, column]
            expected[3, i] = max(expected[3, i], values[3, column])


@njit(cache=True)
def relax_shortcuts(
    ids: np.ndarray,
    tails: np.ndarray,
    heads: np.ndarray,
    totals: np.ndarray,
    choices: np.ndarray,
) -> None:
    for state in range(len(totals)):
        for index in range(len(ids)):
            tail, head = tails[index], heads[index]
            if totals[state, 0, head] < totals[state, 0, tail]:
                totals[state, :, tail] = totals[state, :, head]
                choices[state, tail] = ids[index]
