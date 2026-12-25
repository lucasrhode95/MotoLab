"""Compiled Bellman update over the joint clocks of the lights in view.

A state row lists one value per joint light state, in the order of
``Cycle.observations`` with the last light varying fastest. Clocks run
independently, so advancing one at a time gives the joint expectation. An
infinite cost marks a state with no legal control.
"""

from typing import NamedTuple

import numpy as np
from numba import njit, prange

from .signal_cycle import AMBER, GREEN, RED


class Clocks(NamedTuple):
    """The cycles that run during an edge, one row per light."""

    # Joint states per state of this light, its states, ticks of green, amber
    # and red, and whether states with an unknown remaining time exist.
    layout: np.ndarray
    # Distance from the edge's start to the light, and the amber's seconds.
    approach: np.ndarray


class Handover(NamedTuple):
    """How a wave's next light follows from the one being left, by rows."""

    axis: int  # row in ``Clocks.layout`` of the next light, or -1 for none
    start: np.ndarray
    state: np.ndarray
    chance: np.ndarray


NO_HANDOVER = Handover(
    -1, np.zeros(1, dtype=np.int64), np.zeros(0, dtype=np.int64), np.zeros(0)
)


@njit(cache=True, error_model="numpy")
def _after_change(
    clocks: Clocks,
    axis: int,
    phase: int,
    change: int,
    ticks: int,
    v0: float,
    v1: float,
    length: float,
    braking: float,
) -> int:
    """State after ``ticks`` when the phase ends at ``change``, or -1 if illegal."""
    layout, approach = clocks
    green, amber, red = layout[axis, 2], layout[axis, 3], layout[axis, 4]
    phases = (green, amber, red)
    offset, go = change, False
    phase = (phase + 1) % 3
    while True:
        end = offset + phases[phase]
        if phase == AMBER:
            # A committed edge accelerates steadily across its span.
            part = offset / ticks
            speed = v0 + (v1 - v0) * part
            covered = length * part * (v0 + speed) / max(v0 + v1, 1e-9)
            distance = max(0.0, approach[axis, 0] - covered)
            go = speed * speed > 2 * braking * distance + 1e-9
            if go and (end <= ticks or distance >= speed * approach[axis, 1] - 1e-9):
                return -1
        if end > ticks:
            break
        offset = end
        phase = (phase + 1) % 3
    if phase == GREEN:
        base = 0
    elif phase == RED:
        base = green + 2 * amber
    else:
        base = green + amber if go else green
    return base * (1 + layout[axis, 5]) + end - ticks - 1


@njit(cache=True, error_model="numpy")
def _advance(
    source: np.ndarray,
    target: np.ndarray,
    seen: np.ndarray,
    width: int,
    clocks: Clocks,
    axis: int,
    ticks: int,
    v0: float,
    v1: float,
    length: float,
    braking: float,
    worst: bool,
    illegal: float,
) -> None:
    """Average one row, or take its worst case, over one clock's next states."""
    layout = clocks.layout
    inner, count, unknown = layout[axis, 0], layout[axis, 1], layout[axis, 5]
    green, amber, red = layout[axis, 2], layout[axis, 3], layout[axis, 4]
    for outer in range(0, width, inner * count):
        base = outer
        for mode in range(4):
            phase = (GREEN, AMBER, AMBER, RED)[mode]
            span = (green, amber, amber, red)[mode]
            for i in range(inner):
                seen[i] = 0.0
            for left in range(1, min(ticks, span) + 1):
                known = base + (left - 1) * inner
                after = -1
                if mode != 2:  # a rider who goes on amber clears it
                    after = _after_change(
                        clocks,
                        axis,
                        phase,
                        left,
                        ticks,
                        v0,
                        v1,
                        length,
                        braking,
                    )
                reached = outer + after * inner
                for i in range(inner):
                    value = illegal if after < 0 else source[reached + i]
                    target[known + i] = value
                    seen[i] = max(seen[i], value) if worst else seen[i] + value
                if unknown:
                    # An unknown remaining time is spread evenly over 1 to ``left``.
                    hidden = known + span * inner
                    for i in range(inner):
                        target[hidden + i] = seen[i] if worst else seen[i] / left
            passed = ticks * inner
            first = base + passed
            for k in range(max(0, span * inner - passed)):
                target[first + k] = source[base + k]
            base += span * inner
            if not unknown:
                continue
            first = base + passed
            for step in range(max(0, span - ticks)):
                left = ticks + 1 + step
                share = 1 / left
                still = (step + 1) * share
                row = step * inner
                for i in range(inner):
                    onward = source[base + row + i]
                    target[first + row + i] = (
                        max(seen[i], onward)
                        if worst
                        else seen[i] * share + still * onward
                    )
            base += span * inner


@njit(cache=True, error_model="numpy")
def _hand_over(
    source: np.ndarray,
    target: np.ndarray,
    width: int,
    inner: int,
    handover: Handover,
    count: int,
    worst: bool,
    illegal: float,
) -> int:
    """Replace the next light's states by those of the light being left."""
    states = len(handover.start) - 1
    blocks = width // (inner * count)
    for outer in range(blocks):
        for state in range(states):
            first = (outer * states + state) * inner
            left, right = handover.start[state], handover.start[state + 1]
            for i in range(inner):
                value = 0.0 if right > left else illegal
                for k in range(left, right):
                    onward = source[(outer * count + handover.state[k]) * inner + i]
                    if worst:
                        value = max(value, onward)
                    else:
                        value += handover.chance[k] * onward
                target[first + i] = value
    return blocks * states * inner


@njit(cache=True, error_model="numpy")
def _expect(
    source: np.ndarray,
    buffers: np.ndarray,
    expected: np.ndarray,
    clocks: Clocks,
    handover: Handover,
    ticks: int,
    fraction: float,
    v0: float,
    v1: float,
    length: float,
    braking: float,
    worst: bool,
    illegal: float,
) -> None:
    """Expected, or worst, values of a row after an edge's duration.

    The time between two ticks is shared between them.
    """
    first = True
    for extra in range(2):
        weight = fraction if extra else 1 - fraction
        if weight <= 1e-10:
            continue
        row, other, spare = source, buffers[0], buffers[1]
        width = len(source)
        for axis in range(len(clocks.layout)):
            if ticks + extra:
                _advance(
                    row,
                    other,
                    buffers[2],
                    width,
                    clocks,
                    axis,
                    ticks + extra,
                    v0,
                    v1,
                    length,
                    braking,
                    worst,
                    illegal,
                )
                row, other, spare = other, spare, other
        if handover.axis >= 0:
            inner = clocks.layout[handover.axis, 0]
            count = clocks.layout[handover.axis, 1]
            _hand_over(row, other, width, inner, handover, count, worst, illegal)
            row = other
        for state in range(len(expected)):
            value = row[state] if worst else weight * row[state]
            if first:
                expected[state] = value
            elif worst:
                expected[state] = max(expected[state], value)
            else:
                expected[state] += value
        first = False


@njit(cache=True, error_model="numpy")
def _relax_node(
    tail: int,
    ids: np.ndarray,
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
    braking: float,
    clocks: Clocks,
    handover: Handover,
) -> None:
    """Keep the cheapest of one node's edges for every light state."""
    states = best.shape[2]
    buffers = np.empty((3, max(states, onward.shape[2])))
    expected = np.empty(states)
    costs = best[tail, 0]
    improved = np.full(states, -1)
    for index in range(len(ids)):
        head, price = heads[index], prices[ids[index]]
        _expect(
            onward[head, 0],
            buffers,
            expected,
            clocks,
            handover,
            ticks[index],
            fractions[index],
            speeds[tail],
            speeds[head],
            length,
            braking,
            False,
            np.inf,
        )
        for state in range(states):
            value = price + expected[state]
            if value < costs[state]:
                costs[state] = value
                improved[state] = index
    # Time and fuel are only needed for the edges that were kept.
    for state in range(states):
        index = improved[state]
        if index < 0:
            continue
        head, edge = heads[index], ids[index]
        for total in range(1, 4):
            _expect(
                onward[head, total],
                buffers,
                expected,
                clocks,
                handover,
                ticks[index],
                fractions[index],
                speeds[tail],
                speeds[head],
                length,
                braking,
                total == 3,
                0.0,
            )
            added = seconds[edge] if total == 1 else fuel[edge]
            for other in range(state, states):
                if improved[other] == index:
                    best[tail, total, other] = added + expected[other]
        for other in range(state, states):
            if improved[other] == index:
                choices[tail, other] = edge
                improved[other] = -1


@njit(cache=True, error_model="numpy", parallel=True)
def relax(
    ids: np.ndarray,
    heads: np.ndarray,
    tails: np.ndarray,
    starts: np.ndarray,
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
    braking: float,
    clocks: Clocks,
    handover: Handover,
) -> None:
    """Keep the cheapest edge to one station for every node and light state.

    ``starts`` splits the edges between their ``tails``. ``onward`` and ``best``
    hold score, time, fuel and worst fuel by node and state.
    """
    for group in prange(len(tails)):
        first, last = starts[group], starts[group + 1]
        _relax_node(
            tails[group],
            ids[first:last],
            heads[first:last],
            ticks[first:last],
            fractions[first:last],
            prices,
            seconds,
            fuel,
            onward,
            best,
            choices,
            speeds,
            length,
            braking,
            clocks,
            handover,
        )


@njit(cache=True, error_model="numpy")
def relax_shortcuts(
    ids: np.ndarray,
    tails: np.ndarray,
    heads: np.ndarray,
    prices: np.ndarray,
    totals: np.ndarray,
    choices: np.ndarray,
) -> None:
    """Edges within a station: they carry no time or fuel and never chain."""
    for index in range(len(ids)):
        tail, head, price = tails[index], heads[index], prices[ids[index]]
        for state in range(totals.shape[2]):
            value = price + totals[head, 0, state]
            if value < totals[tail, 0, state]:
                totals[tail, 0, state] = value
                totals[tail, 1:, state] = totals[head, 1:, state]
                choices[tail, state] = ids[index]


@njit(cache=True, error_model="numpy")
def advance_waiting(rows: np.ndarray, clocks: Clocks, ticks: int) -> np.ndarray:
    """Expected totals of nodes that stand still for ``ticks``."""
    result = np.empty_like(rows)
    buffers = np.empty((3, rows.shape[2]))
    for node in range(len(rows)):
        for total in range(4):
            _expect(
                rows[node, total],
                buffers,
                result[node, total],
                clocks,
                NO_HANDOVER,
                ticks,
                0.0,
                0.0,
                0.0,
                0.0,
                1.0,
                total == 3,
                0.0 if total else np.inf,
            )
    return result
