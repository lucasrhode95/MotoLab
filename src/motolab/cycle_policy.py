"""Local signal clocks on the layered riding graph."""

from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass, replace
from math import floor, prod
from typing import Any

import numpy as np

from .cycle_kernel import (
    NO_HANDOVER,
    Clocks,
    Handover,
    advance_waiting,
    relax,
    relax_shortcuts,
)
from .domain import Numeric
from .signal_cycle import (
    AMBER,
    AMBER_GO,
    COLOURS,
    GREEN,
    RED,
    Clock,
    Cycle,
    advance,
    amber_decision,
)
from .signal_policy import PolicyGraph, Signal

# What the driver sees of a light: its clock, or just whether it is closed.
Observation = Clock | bool
# An observation, its probability and the speeds that may act on it.
Variant = tuple[Observation, float, Numeric]
# By station: the edge chosen in each node and joint light state, or -1.
Decisions = list[np.ndarray]
# Station, seconds, fuel and whether the engine was off.
SignalWait = tuple[int, float, float, bool]


@dataclass(frozen=True, slots=True)
class TimedSignal:
    base: Signal
    cycle: Cycle | None
    idle_kg_s: float
    restart_kg: float
    shutdown_s: float
    time_cost: float
    fuel_cost: float
    follows: int | None = (
        None  # index (in the signals tuple) of the previous light in its wave
    )
    lag_s: float = 0.0  # how many seconds this light runs late against that one

    def states(self) -> tuple[Observation, ...]:
        return tuple(self.cycle.observations()) if self.cycle else (False, True)

    def initial(self) -> tuple[tuple[Observation, float], ...]:
        if self.cycle:
            return tuple(self.cycle.initial())
        return ((False, 1 - self.base.probability), (True, self.base.probability))

    def stop(self, state: Observation) -> bool:
        return state.colour in (AMBER, RED) if self.cycle else state

    def waits(self, state: Observation) -> tuple[float, ...]:
        if self.cycle:
            return self.cycle.waits(state)
        return (self.base.wait_s if state else 0.0,)

    def fuel(self, seconds: float) -> tuple[float, bool]:
        off = seconds > 0 and seconds >= self.shutdown_s
        return (self.restart_kg if off else seconds * self.idle_kg_s), off


def choose_cycles(
    signals: Sequence[TimedSignal], limit: int
) -> tuple[TimedSignal, ...]:
    """Reserve binary states first, then spend the remaining budget in route order."""

    def window_start(signal: TimedSignal) -> int:
        # A light that follows another runs its clock from the previous
        # member's station. That stage belongs to the previous member's
        # window; the handover clock it carries there costs no extra states.
        if signal.follows is not None:
            return signals[signal.follows].base.station + 1
        return signal.base.reveal

    last = max(signal.base.station for signal in signals)
    active = np.zeros(last + 1, dtype=np.int64)
    for signal in signals:
        active[window_start(signal) : signal.base.station + 1] += 1
    if active.max() > 8 or 2 ** int(active.max()) > limit:
        raise ValueError(
            "Too many overlapping signal windows. Shorten signal visibility or increase the state budget."
        )
    workload = np.left_shift(1, active)
    selected = []
    for signal in signals:
        window = workload[window_start(signal) : signal.base.station + 1]
        states = len(signal.states())
        if int(window.max()) * states <= 2 * limit:
            window[:] = window // 2 * states
            selected.append(signal)
        else:
            selected.append(replace(signal, cycle=None))
    # A wave shares one clock, so it falls back to the binary model as a whole.
    chains = {}
    for index, signal in enumerate(selected):
        root = index
        while selected[root].follows is not None:
            root = selected[root].follows
        chains.setdefault(root, []).append(index)
    for members in chains.values():
        if len(members) < 2:
            continue
        if any(selected[index].cycle is None for index in members):
            for index in members:
                selected[index] = replace(
                    selected[index], cycle=None, follows=None, lag_s=0.0
                )
    return tuple(selected)


def _ticks_for(seconds: float, width: float) -> tuple[tuple[int, float], ...]:
    whole = floor(seconds / width + 1e-10)
    rest = max(0.0, seconds / width - whole)
    return ((whole, 1 - rest), (whole + 1, rest)) if rest > 1e-10 else ((whole, 1.0),)


def _amber_variants(
    light: TimedSignal,
    state: Clock,
    distance: float,
    speed: Numeric,
    deceleration: float,
) -> tuple[tuple[Clock, Numeric], ...]:
    lower = state.remaining if state.known else 1
    go, safe = amber_decision(
        distance, speed, light.cycle.phase_seconds(AMBER, lower), deceleration
    )
    return (
        (state, safe & ~go),
        (Clock(AMBER_GO, state.remaining, state.known), safe & go),
    )


class CyclePolicy:
    def __init__(
        self,
        graph: PolicyGraph,
        stations: Sequence[float],
        speeds: np.ndarray,
        signals: Sequence[TimedSignal],
        deceleration: float,
        bucket_s: float,
    ):
        self.graph = graph
        self.edges = graph.edges
        self.stations, self.speeds = np.asarray(stations), np.asarray(speeds)
        self.signals, self.deceleration, self.bucket_s = signals, deceleration, bucket_s

        def window_start(light: TimedSignal) -> int:
            # A light that follows another runs its clock from the previous
            # member's station; it is never revealed on its own.
            if light.follows is not None:
                return signals[light.follows].base.station
            return light.base.reveal

        self.before = [
            tuple(
                i
                for i, light in enumerate(signals)
                if window_start(light) < stage <= light.base.station
            )
            for stage in range(graph.count)
        ]
        self.reveals = [
            tuple(
                i
                for i, light in enumerate(signals)
                if light.follows is None and light.base.reveal == stage
            )
            for stage in range(graph.count)
        ]
        self.active = [
            tuple(sorted(old + new)) for old, new in zip(self.before, self.reveals)
        ]
        self.stops = {light.base.station: i for i, light in enumerate(signals)}
        self.successor = {
            light.follows: i
            for i, light in enumerate(signals)
            if light.follows is not None
        }
        self.states = [light.states() for light in signals]
        self.positions = [
            {state: k for k, state in enumerate(states)} for states in self.states
        ]
        self.max_span = max(
            dest - stage for stage, layer in enumerate(graph.layers) for dest in layer
        )
        self.dead_reveal = signals[0].base.reveal
        self.edge_ticks = {}
        self.edge_clocks = {}
        self.initial_variants = {}
        self.replay_kernels = {}
        self.replay_stretches = {}

    @property
    def count(self) -> int:
        return self.graph.count

    def _handover(
        self, light_index: int, clock: Clock
    ) -> tuple[tuple[Clock, float], ...]:
        """Shift the previous light's clock so it describes this light now."""
        light = self.signals[light_index]
        if clock.colour == AMBER_GO:
            clock = Clock(AMBER, clock.remaining, clock.known)
        cycle = light.cycle
        shift = (-round(light.lag_s / self.bucket_s)) % sum(cycle.ticks)
        return tuple(
            (step.clock, step.probability) for step in advance(cycle, clock, shift)
        )

    def _onset(
        self,
        light: TimedSignal,
        start: float,
        end: float,
        v0: Numeric,
        v1: Numeric,
        offset: int,
        ticks: int,
    ) -> tuple[Numeric, Numeric]:
        # A committed spatial edge uses constant acceleration across its span.
        fraction = offset / max(ticks, 1)
        speed = v0 + (v1 - v0) * fraction
        position = start + (end - start) * fraction * (v0 + speed) / np.maximum(
            v0 + v1, 1e-9
        )
        distance = np.maximum(0, self.stations[light.base.station] - position)
        return amber_decision(
            distance, speed, light.cycle.seconds[AMBER], self.deceleration
        )

    def _choices(
        self,
        light: TimedSignal,
        state: Observation,
        ticks: int,
        start: float,
        end: float,
        v0: Numeric,
        v1: Numeric,
    ) -> Iterator[tuple[Observation, float, Numeric, tuple]]:
        """Branches tagged with the speeds for which their amber action is legal."""
        if not light.cycle:
            yield state, 1.0, True, ()
            return
        for branch in advance(light.cycle, state, ticks):
            if state.colour == AMBER_GO and branch.changes:
                yield branch.clock, branch.probability, False, branch.changes
                continue
            legal = True
            go = False
            for offset, phase in branch.changes:
                if phase == AMBER:
                    go, safe = self._onset(light, start, end, v0, v1, offset, ticks)
                    legal = legal & safe
                elif phase == RED:
                    legal = legal & np.logical_not(go)
                    go = False
            if branch.clock.colour == AMBER and branch.changes:
                yield (
                    branch.clock,
                    branch.probability,
                    legal & np.logical_not(go),
                    branch.changes,
                )
                yield (
                    Clock(AMBER_GO, branch.clock.remaining, True),
                    branch.probability,
                    legal & go,
                    branch.changes,
                )
            else:
                yield branch.clock, branch.probability, legal, branch.changes

    def _initial_variants(
        self, stage: int, active_light: int, speeds: Numeric
    ) -> Iterator[Variant]:
        light = self.signals[active_light]
        distance = self.stations[light.base.station] - self.stations[stage]
        for state, probability in light.initial():
            if not probability:
                continue
            if light.cycle and state.colour == AMBER:
                variants = _amber_variants(
                    light, state, distance, speeds, self.deceleration
                )
                for observed, legal in variants:
                    yield observed, probability, legal
            else:
                yield state, probability, True

    def _shape(self, lights: Sequence[int]) -> tuple[int, ...]:
        return tuple(len(self.states[i]) for i in lights)

    def _row(self, stage: int, clocks: dict[int, Observation]) -> int:
        """Joint state of the lights in view at a station."""
        row = 0
        for i in self.active[stage]:
            row = row * len(self.states[i]) + self.positions[i][clocks[i]]
        return row

    def _clocks(self, stage: int, lights: Sequence[int]) -> Clocks:
        """The running cycles among ``lights`` for edges that leave a station."""
        shape = self._shape(lights)
        rows = [
            (
                prod(shape[k + 1 :]),
                shape[k],
                *self.signals[i].cycle.ticks,
                int(not self.signals[i].cycle.countdown),
                self.stations[self.signals[i].base.station] - self.stations[stage],
                self.signals[i].cycle.seconds[AMBER],
            )
            for k, i in enumerate(lights)
            if self.signals[i].cycle
        ]
        table = np.array(rows).reshape(-1, 8)
        return Clocks(table[:, :6].astype(np.int64), table[:, 6:])

    def _edge_context(self, stage: int, dest: int) -> tuple[Clocks, Handover, list]:
        """The clocks that run on the way to ``dest``, and the order of their axes.

        The order follows the lights in view at ``stage``. A wave's next light
        takes the place of the one being left there.
        """
        key = stage, dest
        if key not in self.edge_clocks:
            ahead = self.before[dest] if dest < self.count else ()
            stop = self.stops.get(stage)
            follower = self.successor.get(stop)
            order = [follower if i == stop else i for i in self.active[stage]]
            order = [i for i in order if i in ahead]
            clocks, handover = self._clocks(stage, order), NO_HANDOVER
            if follower in order:
                axis = sum(
                    self.signals[i].cycle is not None
                    for i in order[: order.index(follower)]
                )
                # Riders who stopped leave on a fresh green, so only the open
                # states hand a clock over.
                rows = [
                    []
                    if self.signals[stop].stop(state)
                    else [
                        (self.positions[follower][clock], chance)
                        for clock, chance in self._handover(follower, state)
                    ]
                    for state in self.states[stop]
                ]
                handover = Handover(
                    axis,
                    np.cumsum([0, *map(len, rows)]),
                    np.array([state for row in rows for state, _ in row]),
                    np.array([chance for row in rows for _, chance in row]),
                )
            axes = [ahead.index(i) for i in order]
            self.edge_clocks[key] = clocks, handover, axes
        return self.edge_clocks[key]

    def _ride(
        self, stage: int, pending: dict[int, np.ndarray], price: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """Best control in each node and state after any wait at a station."""
        graph, edges = self.graph, self.edges
        stop = self.stops.get(stage)
        shape = [
            # Where a light has no successor, its state no longer matters.
            1 if i == stop and stop not in self.successor else len(self.states[i])
            for i in self.active[stage]
        ]
        totals = np.zeros((graph.size, 4, prod(shape)))
        totals[:, 0] = np.inf
        chosen = np.full((graph.size, prod(shape)), -1, dtype=np.int32)
        for dest, (ids, tail, head, unique, start) in graph.layers[stage].items():
            if dest == stage:
                continue
            clocks, handover, axes = self._edge_context(stage, dest)
            onward = pending[dest]
            if axes != sorted(axes):
                ahead = self._shape(self.before[dest])
                onward = onward.reshape(graph.size, 4, *ahead)
                onward = onward.transpose(0, 1, *(axis + 2 for axis in axes))
                onward = np.ascontiguousarray(onward).reshape(graph.size, 4, -1)
            key = stage, dest
            if key not in self.edge_ticks:
                duration = edges.time_s[ids] / self.bucket_s
                if not len(clocks.layout):
                    duration = np.zeros(len(ids))
                ticks = np.floor(duration + 1e-10).astype(np.int32)
                self.edge_ticks[key] = ticks, np.maximum(0.0, duration - ticks)
            relax(
                ids,
                head,
                unique,
                start,
                *self.edge_ticks[key],
                price,
                edges.time_s,
                edges.fuel_kg,
                onward,
                totals,
                chosen,
                self.speeds,
                self.stations[min(dest, self.count - 1)] - self.stations[stage],
                self.deceleration,
                clocks,
                handover,
            )
        shortcuts = graph.layers[stage].get(stage)
        if stop is None:
            if shortcuts:
                relax_shortcuts(*shortcuts[:3], price, totals, chosen)
            return totals, chosen
        # A light that shows green allows only some of the launches.
        variants = []
        for stopped in (False, True):
            values, taken = totals.copy(), chosen.copy()
            if shortcuts:
                ids, tail, head = shortcuts[:3]
                if not stopped and graph.open_launch is not None:
                    keep = graph.open_launch(tail, head)
                    ids, tail, head = ids[keep], tail[keep], head[keep]
                relax_shortcuts(ids, tail, head, price, values, taken)
            axis = self.active[stage].index(stop)
            full = [*shape[:axis], len(self.states[stop]), *shape[axis + 1 :]]
            variants.append(
                tuple(
                    np.broadcast_to(x.reshape(*lead, *shape), (*lead, *full)).reshape(
                        *lead, -1
                    )
                    for x, lead in ((values, (graph.size, 4)), (taken, (graph.size,)))
                )
            )
        closed = np.array([self.signals[stop].stop(s) for s in self.states[stop]])
        inner = prod(shape[axis + 1 :])
        closed = np.tile(np.repeat(closed, inner), prod(shape[:axis]))
        (open_values, open_taken), (closed_values, closed_taken) = variants
        return (
            np.where(closed, closed_values, open_values),
            np.where(closed, closed_taken, open_taken),
        )

    def _wait(
        self,
        stage: int,
        stop: int,
        departure: np.ndarray,
        time_price: float,
        fuel_price: float,
    ) -> np.ndarray:
        """Values on arrival at a light, where closed states wait first."""
        active, light = self.active[stage], self.signals[stop]
        shape, axis = self._shape(active), self.active[stage].index(stop)
        others = [i for i in active if i != stop]
        values = departure.reshape(self.graph.size, 4, *shape)
        values = np.moveaxis(values, axis + 2, 2)
        values = values.reshape(self.graph.size, 4, shape[axis], -1).copy()
        states = self.states[stop]
        closed = [k for k, state in enumerate(states) if light.stop(state)]
        # Every closed state leaves alike: in a wave, on a fresh green.
        leaving = closed[0]
        if stop in self.successor:
            green = Clock(GREEN, light.cycle.ticks[GREEN], True)
            leaving = self.positions[stop][green]
        stopped = self.graph.stopped
        rows = np.ascontiguousarray(values[stopped, :, leaving])
        clocks = self._clocks(stage, others)
        # Ticks the other lights may run for, with the chance and the most fuel
        # of each closed state's wait.
        ticks: dict[int, int] = {}
        entries = []
        for k in closed:
            waits = light.waits(states[k])
            for seconds in waits:
                burnt, _ = light.fuel(seconds)
                split = (
                    _ticks_for(seconds, self.bucket_s)
                    if len(clocks.layout)
                    else ((0, 1.0),)
                )
                for tick, chance in split:
                    column = ticks.setdefault(tick, len(ticks))
                    entries.append((k, column, chance / len(waits), seconds, burnt))
        chances = np.zeros((len(states), len(ticks)))
        most_fuel = np.full(chances.shape, -np.inf)
        waited = np.zeros((len(states), 2))
        for k, column, chance, seconds, burnt in entries:
            chances[k, column] += chance
            most_fuel[k, column] = max(most_fuel[k, column], burnt)
            waited[k] += chance * seconds, chance * burnt
        after = np.stack([advance_waiting(rows, clocks, tick) for tick in ticks])
        score = waited @ (light.time_cost + time_price, light.fuel_cost + fuel_price)
        values[np.ix_(~stopped, [0], closed)] = np.inf
        for k in closed:
            used = np.flatnonzero(chances[k])
            reached = after[used]
            total = np.tensordot(chances[k, used], reached[:, :, :3], 1)
            total += np.array([score[k], *waited[k]])[:, None]
            worst = (reached[:, :, 3] + most_fuel[k, used, None, None]).max(axis=0)
            values[stopped, :3, k] = total
            values[stopped, 3, k] = worst
        rest = self._shape(others)
        values = values.reshape(self.graph.size, 4, shape[axis], *rest)
        return np.moveaxis(values, 2, axis + 2).reshape(self.graph.size, 4, -1)

    def _reveal(self, stage: int, values: np.ndarray) -> np.ndarray:
        """Average over what lights that come into view here may show."""
        lights = list(self.active[stage])
        for light in self.reveals[stage]:
            axis = lights.index(light)
            shape = self._shape(lights)
            values = values.reshape(
                self.graph.size, 4, prod(shape[:axis]), shape[axis], -1
            )
            key = stage, light
            if key not in self.initial_variants:
                self.initial_variants[key] = [
                    (self.positions[light][state], chance, np.flatnonzero(legal))
                    for state, chance, legal in (
                        (state, chance, np.broadcast_to(legal, self.graph.size))
                        for state, chance, legal in self._initial_variants(
                            stage, light, self.speeds
                        )
                    )
                ]
            expected = np.zeros((*values.shape[:3], values.shape[4]))
            chances = np.zeros(self.graph.size)
            for state, chance, nodes in self.initial_variants[key]:
                chances[nodes] += chance
                shown = values[nodes, :, :, state]
                expected[nodes, :3] += chance * shown[:, :3]
                expected[nodes, 3] = np.maximum(expected[nodes, 3], shown[:, 3])
            # Every possible colour must have a legal action.
            expected[chances < 1 - 1e-9, 0] = np.inf
            values = expected
            lights.remove(light)
        return np.ascontiguousarray(values.reshape(self.graph.size, 4, -1))

    def backward(
        self,
        time_price=0.0,
        fuel_price=0.0,
        progress: Callable[[int], None] | None = None,
    ) -> tuple[np.ndarray, Decisions]:
        """Expected score, time and fuel and the worst fuel of the best controls."""
        graph, edges = self.graph, self.edges
        price = edges.costs + time_price * edges.time_s + fuel_price * edges.fuel_kg
        pending = {graph.count: np.zeros((graph.size, 4, 1))}
        decisions = [np.empty(0)] * graph.count
        dead = None
        for stage in range(graph.count - 1, -1, -1):
            if progress is not None:
                progress(graph.count - stage)
            values, decisions[stage] = self._ride(stage, pending, price)
            stop = self.stops.get(stage)
            if stop is not None:
                values = self._wait(stage, stop, values, time_price, fuel_price)
            pending[stage] = self._reveal(stage, values)
            if (
                dead is None
                and self.reveals[stage]
                and not np.isfinite(pending[stage][:, 0]).any()
            ):
                # Stages descend, so the first dead reveal is the deepest one.
                # Later ones are dead only because infeasibility propagates.
                dead = stage
            pending.pop(stage + self.max_span, None)
        if dead is not None:
            self.dead_reveal = dead
        return pending[0][graph.source, :, 0], decisions

    def follow(
        self, decisions: Decisions, rng: np.random.Generator, *, green_only=False
    ) -> tuple[np.ndarray, list[SignalWait], list[dict[str, Any]]] | None:
        """Sample the same conditional transitions used in the backward pass."""
        graph, edges = self.graph, self.edges
        node, elapsed = graph.source, 0.0
        clocks, path, waits, observed = {}, [], [], {}
        checkpoint, attempts = None, 0
        while node != graph.sink:
            stage, local = divmod(node, graph.size)
            if not self.active[stage]:
                stretch, node, duration = self._ordinary_stretch(decisions, node)
                path.extend(stretch)
                elapsed += duration
                continue
            if green_only and not clocks and checkpoint is None:
                checkpoint = node, elapsed, len(path), len(waits), tuple(observed)
                attempts = 0
            speed = self.speeds[local]
            for index in self.reveals[stage]:
                if index in clocks:
                    continue
                variants = [
                    (state, chance)
                    for state, chance, legal in self._initial_variants(
                        stage, index, speed
                    )
                    if legal
                ]
                clocks[index] = self._sample(variants, rng)
                state = clocks[index]
                colour = (
                    COLOURS[state.colour]
                    if self.signals[index].cycle
                    else ("red" if state else "green")
                )
                observed[index] = {
                    "distance_m": self.stations[self.signals[index].base.station],
                    "changes": [(elapsed, colour)],
                }
            if stage in self.stops:
                index = self.stops[stage]
                light, state = self.signals[index], clocks[index]
                trace = observed[index]
                if "arrival_s" not in trace:
                    trace["arrival_s"] = elapsed
                    trace["arrival_colour"] = (
                        COLOURS[state.colour]
                        if light.cycle
                        else ("red" if state else "green")
                    )
                    if green_only and trace["arrival_colour"] != "green":
                        attempts += 1
                        if attempts == 128:
                            return None
                        node, elapsed, length, wait_count, finished = checkpoint
                        del path[length:]
                        del waits[wait_count:]
                        observed = {i: observed[i] for i in finished}
                        clocks.clear()
                        continue
                    if light.stop(state):
                        if not graph.stopped[local]:
                            raise RuntimeError(
                                "The sampled strategy entered a stop line without stopping."
                            )
                        values = light.waits(state)
                        wait = (
                            values[rng.integers(len(values))]
                            if len(values) > 1
                            else values[0]
                        )
                        fuel, off = light.fuel(wait)
                        waits.append((stage, wait, fuel, off))
                        if light.cycle and state.colour == AMBER:
                            trace["changes"].append(
                                (elapsed + wait - light.cycle.seconds[RED], "red")
                            )
                        trace["changes"].append((elapsed + wait, "green"))
                        self._sample_advance(
                            clocks,
                            observed,
                            elapsed,
                            wait,
                            stage,
                            stage,
                            0,
                            0,
                            rng,
                            skip=index,
                        )
                        elapsed += wait
                        if index in self.successor:
                            # The plan leaves on the green that just started.
                            clocks[index] = Clock(GREEN, light.cycle.ticks[GREEN], True)
                    trace["departure_s"] = elapsed
            edge = decisions[stage][local, self._row(stage, clocks)]
            if edge < 0:
                raise RuntimeError("A sampled signal observation has no legal control.")
            path.append(edge)
            destination, head = divmod(int(edges.heads[edge]), graph.size)
            if destination > stage:
                if stage in self.stops:
                    index = self.stops[stage]
                    follower = self.successor.get(index)
                    if follower is not None:
                        # Hand the clock to the next light of the wave, shifted
                        # so it describes that light at this moment.
                        clock = self._sample(
                            self._handover(follower, clocks[index]), rng
                        )
                        clocks[follower] = clock
                        observed[follower] = {
                            "distance_m": self.stations[
                                self.signals[follower].base.station
                            ],
                            "changes": [
                                (
                                    elapsed,
                                    COLOURS[clock.colour],
                                )
                            ],
                        }
                    del clocks[index]
                    if not clocks:
                        checkpoint = None
                seconds = edges.time_s[edge]
                if clocks:
                    self._sample_advance(
                        clocks,
                        observed,
                        elapsed,
                        seconds,
                        stage,
                        destination,
                        speed,
                        self.speeds[head],
                        rng,
                    )
                elapsed += seconds
            node = int(edges.heads[edge])
        return np.asarray(path, dtype=np.int32), waits, list(observed.values())

    def _ordinary_stretch(
        self, decisions: Decisions, start: int
    ) -> tuple[list[int], int, float]:
        if start in self.replay_stretches:
            return self.replay_stretches[start]
        node, elapsed, path = start, 0.0, []
        while node != self.graph.sink:
            stage, local = divmod(node, self.graph.size)
            if self.active[stage]:
                break
            edge = int(decisions[stage][local, 0])
            if edge < 0:
                raise RuntimeError("A sampled trip has no continuation.")
            path.append(edge)
            elapsed += self.edges.time_s[edge]
            node = int(self.edges.heads[edge])
        stretch = path, node, elapsed
        self.replay_stretches[start] = stretch
        return stretch

    def _sample_advance(
        self,
        clocks: dict[int, Observation],
        observed: dict[int, dict[str, Any]],
        elapsed: float,
        seconds: float,
        stage: int,
        dest: int,
        v0: float,
        v1: float,
        rng: np.random.Generator,
        skip: int | None = None,
    ) -> None:
        dynamic = [i for i in clocks if i != skip and self.signals[i].cycle]
        if not dynamic:
            return
        ticks = self._sample(_ticks_for(seconds, self.bucket_s), rng)
        for i in dynamic:
            state = clocks[i]
            key = (i, state, ticks, stage, dest, v0, v1)
            if key not in self.replay_kernels:
                choices = self._choices(
                    self.signals[i],
                    state,
                    ticks,
                    self.stations[stage],
                    self.stations[dest],
                    v0,
                    v1,
                )
                self.replay_kernels[key] = [
                    ((after, changes), probability)
                    for after, probability, legal, changes in choices
                    if legal
                ]
            clocks[i], changes = self._sample(self.replay_kernels[key], rng)
            for offset, colour in changes:
                observed[i]["changes"].append(
                    (elapsed + seconds * offset / ticks, COLOURS[colour])
                )

    @staticmethod
    def _sample(variants: Sequence[tuple[Any, float]], rng: np.random.Generator) -> Any:
        if len(variants) == 1:
            return variants[0][0]
        draw = rng.random()
        for state, probability in variants:
            draw -= probability
            if draw < 0:
                return state
        if variants and abs(draw) < 1e-9:
            return variants[-1][0]
        raise RuntimeError("The sampled signal has no legal observation.")
