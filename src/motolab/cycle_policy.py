"""Local signal clocks on the layered riding graph."""

from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass, replace
from itertools import product
from math import floor, prod
from typing import Any

import numpy as np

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
from .signal_policy import EdgeGroup, PolicyGraph, Signal, group_edges, improve

# What the driver sees of a light: its clock, or just whether it is closed.
Observation = Clock | bool
# An observation, its probability and the edges or speeds that may act on it.
Variant = tuple[Any, float, Numeric]
# By the observations of the lights in view: score, time, fuel and worst fuel
# per state, and the edge chosen in each state.
Values = dict[tuple[Observation, ...], np.ndarray]
Decisions = dict[tuple[Observation, ...], np.ndarray]
# Edges that take the same whole ticks: the ticks, their positions in the group,
# their share of the duration, tails and heads.
TickGroup = tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray]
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
        self.handover_cache = {}
        self.states = [light.states() for light in signals]
        self.waits = [
            {state: self._wait_totals(light, state) for state in states}
            for light, states in zip(signals, self.states)
        ]
        self.max_span = max(
            dest - stage for stage, layer in enumerate(graph.layers) for dest in layer
        )
        self.dead_reveal = signals[0].base.reveal
        self.packed_timings = {}
        self.replay_kernels = {}
        self.replay_stretches = {}
        self.clock_maxima = {}
        for stage, layer in enumerate(graph.layers):
            active = self.active[stage]
            if len(active) != 1 or stage in self.stops:
                continue
            cycle = signals[active[0]].cycle
            if cycle:
                limit = max(
                    (
                        int(self.edges.time_s[group[0]].max() / bucket_s) + 2
                        for dest, group in layer.items()
                        if dest != stage
                    ),
                    default=0,
                )
                self.clock_maxima[cycle] = max(limit, self.clock_maxima.get(cycle, 0))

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
        if shift == 0:
            return ((clock, 1.0),)
        key = (light_index, clock)
        if key not in self.handover_cache:
            self.handover_cache[key] = tuple(
                (step.clock, step.probability) for step in advance(cycle, clock, shift)
            )
        return self.handover_cache[key]

    @staticmethod
    def _wait_totals(light: TimedSignal, state: Observation) -> np.ndarray:
        waits = light.waits(state)
        fuel = [light.fuel(seconds)[0] for seconds in waits]
        time, mass = sum(waits) / len(waits), sum(fuel) / len(fuel)
        return np.array(
            [light.time_cost * time + light.fuel_cost * mass, time, mass, max(fuel)]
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

    @staticmethod
    def _expect(
        values: Values, columns: np.ndarray, variants: Iterable[Variant]
    ) -> np.ndarray:
        """Average some columns of the values over the observations that can follow."""
        from .cycle_kernel import add_branch

        width = len(columns)
        expected = np.zeros((4, width))
        probability = np.zeros(width)
        for value, weight, allowed in variants:
            allowed = np.broadcast_to(allowed, (width,))
            if not allowed.any() or weight <= 0:
                continue
            add_branch(values[value], columns, weight, allowed, expected, probability)
        # Every possible branch must have a legal action.
        expected[0, probability < 1 - 1e-9] = np.inf
        return expected

    def _reveal(self, stage: int, local_values: Values) -> Values:
        if not self.reveals[stage]:
            return local_values
        before, after = self.before[stage], self.active[stage]
        variants = {
            i: tuple(self._initial_variants(stage, i, self.speeds))
            for i in self.reveals[stage]
        }
        values = {}
        for known in product(*(self.states[i] for i in before)):
            observation = dict(zip(before, known, strict=True))
            branches = [
                ((observation[i], 1, True),) if i in observation else variants[i]
                for i in after
            ]
            values[known] = self._expect(
                local_values, np.arange(self.graph.size), self._joint(branches)
            )
        return values

    @staticmethod
    def _joint(branches: Iterable[Iterable[tuple]]) -> Iterator[Variant]:
        for choice in product(*branches):
            state = tuple(item[0] for item in choice)
            probability = prod(item[1] for item in choice)
            legal = True
            for item in choice:
                legal = legal & item[2]
            yield state, probability, legal

    def _by_ticks(self, group: EdgeGroup) -> list[TickGroup]:
        """The edges by duration, shared between the two nearest whole ticks."""
        ids, tail, head, _, _ = group
        duration = self.edges.time_s[ids] / self.bucket_s
        whole = np.floor(duration + 1e-10).astype(np.int32)
        remainder = np.maximum(0.0, duration - whole)
        groups = []
        for extra, weight in ((0, 1 - remainder), (1, remainder)):
            offsets = whole + extra
            for tick in np.unique(offsets[weight > 1e-10]):
                members = np.flatnonzero((offsets == tick) & (weight > 1e-10))
                groups.append(
                    (tick, members, weight[members], tail[members], head[members])
                )
        return groups

    def _onward(
        self,
        stage: int,
        dest: int,
        tick_groups: list[TickGroup],
        width: int,
        clocks: dict[int, Observation],
        continuation: Values,
    ) -> np.ndarray:
        """Average each edge's continuation over the observations it can produce."""
        expected = np.zeros((4, width))
        start, end = self.stations[stage], self.stations[dest]
        for tick, members, weight, tails, heads in tick_groups:
            origin, target = self.speeds[tails], self.speeds[heads]
            branches = []
            for i in self.before[dest]:
                if i in clocks:
                    branches.append(
                        tuple(
                            self._choices(
                                self.signals[i],
                                clocks[i],
                                tick,
                                start,
                                end,
                                origin,
                                target,
                            )
                        )
                    )
                    continue
                # This light is the successor of the stop at this stage: its
                # clock is handed over from the one that follows.
                handed = self._handover(i, clocks[self.signals[i].follows])
                branches.append(
                    tuple(
                        (after, chance * probability, legal)
                        for state, chance in handed
                        for after, probability, legal, _ in self._choices(
                            self.signals[i],
                            state,
                            tick,
                            start,
                            end,
                            origin,
                            target,
                        )
                    )
                )
            values = self._expect(continuation, heads, self._joint(branches))
            expected[:3, members] += weight * values[:3]
            expected[3, members] = np.maximum(expected[3, members], values[3])
        return expected

    def _single_clock(
        self,
        stage: int,
        index: int,
        layer: dict[int, EdgeGroup],
        packed: dict[int, np.ndarray],
        price: np.ndarray,
    ) -> tuple[Values, Decisions]:
        from .cycle_kernel import clock_kernel, relax_clock, relax_shortcuts

        states = self.states[index]
        light = self.signals[index]
        best = np.zeros((len(states), 4, self.graph.size))
        best[:, 0] = np.inf
        actions = np.full((len(states), self.graph.size), -1, dtype=np.int32)
        for dest, (ids, tail, head, _, _) in layer.items():
            if dest == stage:
                continue
            key = stage, dest
            if key not in self.packed_timings:
                duration = self.edges.time_s[ids] / self.bucket_s
                ticks = np.floor(duration + 1e-10).astype(np.int32)
                fractions = np.maximum(0.0, duration - ticks)
                self.packed_timings[key] = ticks, fractions
            ticks, fractions = self.packed_timings[key]
            limit = self.clock_maxima[light.cycle]
            relax_clock(
                ids,
                tail,
                head,
                ticks,
                fractions,
                price,
                self.edges.time_s,
                self.edges.fuel_kg,
                packed[dest],
                best,
                actions,
                self.speeds,
                self.stations[dest] - self.stations[stage],
                self.stations[light.base.station] - self.stations[stage],
                light.cycle.seconds[AMBER],
                self.deceleration,
                limit + 1,
                clock_kernel(light.cycle, limit),
            )
        if stage in layer:
            relax_shortcuts(*layer[stage][:3], best, actions)
        return {(state,): best[i] for i, state in enumerate(states)}, {
            (state,): actions[i] for i, state in enumerate(states)
        }

    def _waiting_values(
        self,
        stage: int,
        stop: int,
        departure: Values,
        time_price: float,
        fuel_price: float,
    ) -> Values:
        active, light = self.active[stage], self.signals[stop]
        position = self.stations[stage]
        stopping = active.index(stop)
        fresh = (
            Clock(GREEN, light.cycle.ticks[GREEN], True)
            if stop in self.successor
            else None
        )
        served = {}
        for key, following in departure.items():
            state = key[stopping]
            if not light.stop(state):
                served[key] = following
                continue
            if not any(i != stop and self.signals[i].cycle for i in active):
                if fresh is not None:
                    departure_key = key[:stopping] + (fresh,) + key[stopping + 1 :]
                    values = departure[departure_key].copy()
                else:
                    values = following.copy()
                wait = self.waits[stop][state]
                values += wait[:, None]
                values[0] += time_price * wait[1] + fuel_price * wait[2]
            else:
                waits = light.waits(state)
                values = np.zeros_like(following)
                for seconds in waits:
                    fuel, _ = light.fuel(seconds)
                    for ticks, probability in _ticks_for(seconds, self.bucket_s):
                        branches = [
                            ((fresh if fresh is not None else clock, 1, True),)
                            if i == stop
                            else tuple(
                                self._choices(
                                    self.signals[i],
                                    clock,
                                    ticks,
                                    position,
                                    position,
                                    0,
                                    0,
                                )
                            )
                            for i, clock in zip(active, key, strict=True)
                        ]
                        onward = self._expect(
                            departure,
                            np.arange(self.graph.size),
                            self._joint(branches),
                        )
                        immediate = (
                            (light.time_cost + time_price) * seconds
                            + (light.fuel_cost + fuel_price) * fuel,
                            seconds,
                            fuel,
                        )
                        values[:3] += (
                            probability
                            / len(waits)
                            * (onward[:3] + np.array(immediate)[:, None])
                        )
                        values[3] = np.maximum(values[3], onward[3] + fuel)
            values[0, ~self.graph.stopped] = np.inf
            served[key] = values
        return served

    def backward(
        self,
        time_price=0.0,
        fuel_price=0.0,
        progress: Callable[[int], None] | None = None,
    ) -> tuple[np.ndarray, list[Decisions]]:
        graph, edges = self.graph, self.edges
        price = edges.costs + time_price * edges.time_s + fuel_price * edges.fuel_kg
        pending, packed, decisions = {}, {}, [None] * graph.count
        dead = None
        for stage in range(graph.count - 1, -1, -1):
            if progress is not None:
                progress(graph.count - stage)
            layer = graph.layers[stage]
            active, stop = self.active[stage], self.stops.get(stage)
            local, actions = {}, {}
            single_clock = (
                len(active) == 1
                and stop is None
                and self.signals[active[0]].cycle
                and all(dest == stage or dest in packed for dest in layer)
            )
            if single_clock:
                local, actions = self._single_clock(
                    stage, active[0], layer, packed, price
                )
            # Light states share how each edge's duration splits into ticks.
            by_ticks = {
                dest: self._by_ticks(group)
                for dest, group in layer.items()
                if not single_clock
                and dest not in (stage, graph.count)
                and any(self.signals[i].cycle for i in self.before[dest])
            }
            shared_departure = {}
            for key in (
                () if single_clock else product(*(self.states[i] for i in active))
            ):
                clocks = dict(zip(active, key, strict=True))
                stopped = stop is not None and self.signals[stop].stop(clocks[stop])
                if (
                    stop is not None
                    and len(active) == 1
                    and stopped in shared_departure
                    and stop not in self.successor
                ):
                    local[key], actions[key] = shared_departure[stopped]
                    continue
                totals = np.zeros((4, graph.size))
                totals[0] = np.inf
                chosen = np.full(graph.size, -1, dtype=np.int32)
                for dest, group in layer.items():
                    if dest == stage:
                        continue
                    if dest == graph.count:
                        onward = np.zeros((4, len(group[0])))
                    elif dest in by_ticks:
                        onward = self._onward(
                            stage,
                            dest,
                            by_ticks[dest],
                            len(group[0]),
                            clocks,
                            pending[dest],
                        )
                    else:
                        observed = tuple(clocks[i] for i in self.before[dest])
                        onward = pending[dest][observed][:, group[2]]
                    improved = improve(group, onward, price, totals, chosen)
                    if improved is not None:
                        origin, taken = improved
                        totals[1, origin] += edges.time_s[taken]
                        totals[2:, origin] += edges.fuel_kg[taken]
                if stage in layer:
                    group = layer[stage]
                    if (
                        stop is not None
                        and not stopped
                        and graph.open_launch is not None
                    ):
                        ids, tail, head, _, _ = group
                        keep = graph.open_launch(tail, head)
                        group = group_edges(ids[keep], tail[keep], head[keep])
                    if len(group[0]):
                        # These edges only enter coast or launch states. They
                        # carry no fuel or time and cannot follow each other.
                        improve(group, totals[:, group[2]], price, totals, chosen)
                local[key], actions[key] = totals, chosen
                if stop is not None and len(active) == 1:
                    shared_departure[stopped] = totals, chosen
            if stop is not None:
                local = self._waiting_values(stage, stop, local, time_price, fuel_price)
            pending[stage], decisions[stage] = self._reveal(stage, local), actions
            before = self.before[stage]
            if len(before) == 1 and self.signals[before[0]].cycle:
                packed[stage] = np.stack(tuple(pending[stage].values()))
            if self.reveals[stage] and not any(
                np.isfinite(v[0]).any() for v in pending[stage].values()
            ):
                # Stages descend, so the first dead reveal is the deepest one.
                # Later ones are dead only because infeasibility propagates.
                if dead is None:
                    dead = stage
            pending.pop(stage + self.max_span, None)
            packed.pop(stage + self.max_span, None)
        if dead is not None:
            self.dead_reveal = dead
        return pending[0][()][:, graph.source], decisions

    def follow(
        self, decisions: list[Decisions], rng: np.random.Generator, *, green_only=False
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
            edge = decisions[stage][tuple(clocks[i] for i in self.active[stage])][local]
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
        self, decisions: list[Decisions], start: int
    ) -> tuple[list[int], int, float]:
        if start in self.replay_stretches:
            return self.replay_stretches[start]
        node, elapsed, path = start, 0.0, []
        while node != self.graph.sink:
            stage, local = divmod(node, self.graph.size)
            if self.active[stage]:
                break
            edge = int(decisions[stage][()][local])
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
