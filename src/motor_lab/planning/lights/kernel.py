"""Compiled Bellman update over the joint clocks of the lights in view.

A state row lists one value per joint light state, in the order of
``Cycle.observations`` with the last light varying fastest. Clocks run
independently, so advancing one at a time gives the joint expectation. An
infinite cost marks a state with no legal control.
"""

from typing import NamedTuple

import numpy as np
from numba import njit, prange

from ...compiled import compiled, formula
from .cycle import AMBER, GREEN, RED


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


@formula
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


@formula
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


@formula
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


@formula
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


class Moves(NamedTuple):
    """The edges from one station to another, sorted so that work can be shared.

    What the lights may do during an edge depends on both speeds and the time,
    not on the gears. A run holds the edges that agree on those: they leave at
    one speed, reach one node and take equally long.
    """

    ids: np.ndarray
    tails: np.ndarray
    heads: np.ndarray
    runs: np.ndarray  # where each run starts, and the end
    speeds: np.ndarray  # the runs where each starting speed starts, and the end
    ticks: np.ndarray  # whole ticks by run, and the rest
    fractions: np.ndarray


def share_moves(
    ids: np.ndarray,
    tails: np.ndarray,
    heads: np.ndarray,
    speeds: np.ndarray,
    ticks: np.ndarray,
) -> Moves:
    """Sort edges into runs. ``speeds`` go by node and ``ticks`` by edge."""
    start = speeds[tails]
    order = np.lexsort((ticks, heads, start))
    ids, tails, heads, start, ticks = (
        values[order] for values in (ids, tails, heads, start, ticks)
    )
    faster = np.diff(start) > 0
    new = faster | (np.diff(heads) != 0) | (np.diff(ticks) != 0)
    runs = np.r_[0, np.flatnonzero(new) + 1, len(ids)]
    first_runs = np.searchsorted(runs, np.flatnonzero(faster) + 1)
    ticks = ticks[runs[:-1]]
    whole = np.floor(ticks + 1e-10).astype(np.int32)
    return Moves(
        ids,
        tails,
        heads,
        runs,
        np.r_[0, first_runs, len(runs) - 1],
        whole,
        np.maximum(0.0, ticks - whole),
    )


@formula
def _keep_cheaper(
    price: float, onward: np.ndarray, costs: np.ndarray, choices: np.ndarray, edge: int
) -> None:
    for state in range(len(costs)):
        value = price + onward[state]
        if value < costs[state]:
            costs[state] = value
            choices[state] = edge


@formula
def _holds(choices: np.ndarray, edge: int) -> bool:
    for state in range(len(choices)):
        if choices[state] == edge:
            return True
    return False


@njit(cache=True, error_model="numpy", parallel=True)
def relax(
    moves: Moves,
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

    ``onward`` and ``best`` hold score, time, fuel and worst fuel by node and
    state.
    """
    ids, tails, heads, runs = moves.ids, moves.tails, moves.heads, moves.runs
    states = best.shape[2]
    # Edges that leave at different speeds never share a node.
    for group in prange(len(moves.speeds) - 1):
        buffers = np.empty((3, max(states, onward.shape[2])))
        expected = np.empty(states)
        for keeping in (True, False):
            for run in range(moves.speeds[group], moves.speeds[group + 1]):
                first, last = runs[run], runs[run + 1]
                head, v0 = heads[first], speeds[tails[first]]
                if keeping:
                    _expect(
                        onward[head, 0],
                        buffers,
                        expected,
                        clocks,
                        handover,
                        moves.ticks[run],
                        moves.fractions[run],
                        v0,
                        speeds[head],
                        length,
                        braking,
                        False,
                        np.inf,
                    )
                    for at in range(first, last):
                        edge = ids[at]
                        _keep_cheaper(
                            prices[edge],
                            expected,
                            best[tails[at], 0],
                            choices[tails[at]],
                            edge,
                        )
                    continue
                # Time and fuel are only needed for the edges that were kept.
                kept = False
                for at in range(first, last):
                    kept = kept or _holds(choices[tails[at]], ids[at])
                if not kept:
                    continue
                for part in range(1, 4):
                    _expect(
                        onward[head, part],
                        buffers,
                        expected,
                        clocks,
                        handover,
                        moves.ticks[run],
                        moves.fractions[run],
                        v0,
                        speeds[head],
                        length,
                        braking,
                        part == 3,
                        0.0,
                    )
                    for at in range(first, last):
                        edge, tail = ids[at], tails[at]
                        added = seconds[edge] if part == 1 else fuel[edge]
                        for state in range(states):
                            if choices[tail, state] == edge:
                                best[tail, part, state] = added + expected[state]


@compiled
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


@compiled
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
