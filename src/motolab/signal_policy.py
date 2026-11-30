"""Backward optimization on a shared graph with local signal information."""

from dataclasses import dataclass
from itertools import product

import numpy as np

from .progress import StageProgress

PRICE_PASSES = 256


@dataclass(frozen=True, slots=True)
class Signal:
    reveal: int
    station: int
    probability: float
    wait_s: float
    fuel_kg: float
    cost: float
    engine_off: bool


def assignments(mask):
    """All possible choices of closed bits in this set of lights."""
    subset = mask
    while True:
        yield subset
        if subset == 0:
            break
        subset = (subset - 1) & mask


def weighted_assignments(lights):
    for states in product((0, 1), repeat=len(lights)):
        outcome, chance = 0, 1.0
        for closed, (bit, probability) in zip(states, lights, strict=True):
            outcome |= bit if closed else 0
            chance *= probability if closed else 1 - probability
        if chance:
            yield outcome, chance


def average_continuations(values, known, variants):
    if len(variants) == 1:
        return values[known | variants[0][0]]
    expected = np.zeros_like(next(iter(values.values())))
    for observed, chance in variants:
        branch = values[known | observed]
        expected[:3] += chance * branch[:3]
        np.maximum(expected[3], branch[3], out=expected[3])
    return expected


class SignalPolicy:
    def __init__(self, edges, size, source, sink, stopped, open_launch, signals):
        self.edges = edges
        self.size, self.source, self.sink = size, source, sink
        self.stopped, self.open_launch = stopped, open_launch
        self.count = sink // size
        reveals = [[] for _ in range(self.count)]
        stops = {}
        lights = []
        for index, signal in enumerate(signals):
            light = (1 << index, signal.probability)
            reveals[signal.reveal].append(light)
            lights.append(light)
            stops[signal.station] = (1 << index, signal)
        self.reveal_mask, self.known_mask, self.before_mask, self.branches = (
            [],
            [],
            [],
            [],
        )
        self.stops = stops
        active = 0
        for stage, opening in enumerate(reveals):
            new_mask = sum(bit for bit, _ in opening)
            if (active | new_mask).bit_count() > 8:
                raise ValueError(
                    "More than eight signal visibility windows overlap at one station. "
                    "Shorten the visibility distance or set some lights to a fixed state."
                )
            self.before_mask.append(active)
            self.reveal_mask.append(new_mask)
            active |= new_mask
            self.known_mask.append(active)
            self.branches.append(list(weighted_assignments(opening)))
            if stage in stops:
                active ^= stops[stage][0]

        tail_stage = edges.tails // size
        offsets = np.searchsorted(tail_stage, np.arange(self.count + 1))
        self.layers = []
        self.crossings = {}
        for stage, (left, right) in enumerate(zip(offsets, offsets[1:])):
            ids = np.arange(left, right, dtype=np.int32)
            joined = edges.heads[ids] // size
            destinations = {}
            for dest in np.unique(joined):
                if stage < dest < self.count:
                    hidden = self.before_mask[dest] & ~self.known_mask[stage]
                    if hidden:
                        self.crossings[stage, dest] = list(
                            weighted_assignments(
                                [light for light in lights if hidden & light[0]]
                            )
                        )
                group = ids[joined == dest]
                tail = edges.tails[group] % size
                order = np.argsort(tail, kind="stable")
                group, tail = group[order], tail[order]
                unique, start = np.unique(tail, return_index=True)
                destinations[int(dest)] = (
                    group,
                    tail,
                    edges.heads[group] % size,
                    unique,
                    start,
                )
            self.layers.append(destinations)

    @staticmethod
    def _relax(edge_group, onward, price, totals, chosen):
        ids, tail, head, unique, start = edge_group
        candidate = price[ids] + onward[0, head]
        minima = np.minimum.reduceat(candidate, start)
        improving = minima < totals[0, unique]
        if not improving.any():
            return
        threshold = np.full(totals.shape[1], np.inf)
        threshold[unique[improving]] = minima[improving]
        keep = np.isfinite(candidate) & (candidate == threshold[tail])
        best = np.full(totals.shape[1], np.iinfo(np.int32).max, dtype=np.int32)
        # Candidate indices are in tail order. Retain one edge per state.
        np.minimum.at(best, tail[keep], np.flatnonzero(keep))
        origin = unique[improving]
        selected = best[origin]
        totals[:, origin] = onward[:, head[selected]]
        totals[0, origin] = candidate[selected]
        chosen[origin] = ids[selected]
        return origin, ids[selected]

    def backward(self, time_price=0.0, fuel_price=0.0, progress=None):
        """Return priced cost, expected time and fuel, and a policy per layer."""
        edges = self.edges
        price = edges.costs + time_price * edges.time_s + fuel_price * edges.fuel_kg
        pending, decisions = {}, [None] * self.count
        terminal = np.zeros((4, self.size))
        self.dead_reveal = next(i for i, mask in enumerate(self.reveal_mask) if mask)
        # Stages descend, so the first dead reveal is the deepest one. Later
        # ones are dead only because infeasibility propagates backward.
        dead = None
        max_span = max(
            (dest - stage for stage, layer in enumerate(self.layers) for dest in layer),
            default=1,
        )
        for stage in range(self.count - 1, -1, -1):
            if progress is not None:
                progress(self.count - stage)
            layer = self.layers[stage]
            local_values, actions = {}, {}
            stop = self.stops.get(stage)
            for mask in assignments(self.known_mask[stage]):
                closed = stop is not None and bool(mask & stop[0])
                timed = np.zeros((4, self.size))
                timed[0] = np.inf
                chosen = np.full(self.size, -1, dtype=np.int32)
                for dest, group in layer.items():
                    if dest == stage:
                        continue
                    if dest == self.count:
                        onward = terminal
                    else:
                        known = mask & self.before_mask[dest]
                        # A committed glide can pass a reveal. No action is
                        # taken during the glide, so price its downstream
                        # continuation before the newly seen states are known.
                        variants = self.crossings.get((stage, dest), ((0, 1),))
                        onward = average_continuations(pending[dest], known, variants)
                    update = self._relax(group, onward, price, timed, chosen)
                    if update is not None:
                        origins, selected = update
                        timed[1, origins] += edges.time_s[selected]
                        timed[2:, origins] += edges.fuel_kg[selected]
                if stage in layer:
                    group = layer[stage]
                    if stop is not None and not closed and self.open_launch is not None:
                        ids, tail, head, _, _ = group
                        keep = self.open_launch(tail, head)
                        tail = tail[keep]
                        unique, start = np.unique(tail, return_index=True)
                        group = ids[keep], tail, head[keep], unique, start
                    if len(group[0]):
                        # Same-station edges only enter coast or launch states.
                        # They carry no fuel or time and cannot follow each other.
                        self._relax(group, timed, price, timed, chosen)
                if closed:
                    signal = stop[1]
                    timed[:, self.stopped] += np.array(
                        [
                            signal.cost
                            + time_price * signal.wait_s
                            + fuel_price * signal.fuel_kg,
                            signal.wait_s,
                            signal.fuel_kg,
                            signal.fuel_kg,
                        ]
                    )[:, None]
                    timed[0, ~self.stopped] = np.inf
                    chosen[~self.stopped] = -1
                local_values[mask], actions[mask] = timed, chosen

            arrivals = {}
            for mask in assignments(self.before_mask[stage]):
                expected = average_continuations(
                    local_values, mask, self.branches[stage]
                )
                arrivals[mask] = expected
                if self.reveal_mask[stage] and not np.isfinite(expected[0]).any():
                    if dead is None:
                        dead = stage
            pending[stage], decisions[stage] = arrivals, actions
            pending.pop(stage + max_span, None)
        if dead is not None:
            self.dead_reveal = dead
        return pending[0][0][:, self.source], decisions

    def follow(self, decisions, outcome):
        """Return edge IDs by making only the observations reached so far."""
        node, path = self.source, []
        while node != self.sink:
            stage, local = divmod(node, self.size)
            chosen = decisions[stage][outcome & self.known_mask[stage]][local]
            if chosen < 0:
                return None
            path.append(chosen)
            node = int(self.edges.heads[chosen])
        return np.asarray(path, dtype=np.int32)


def price_policy(policy, limit, fuel_budget, goal, progress=None):
    """Bracket the expected-time constraint and the marginal lateness cost."""
    best = None
    stage = StageProgress(progress, "pricing", PRICE_PASSES)
    stations = StageProgress(progress, "policy", policy.count)
    passes = 0

    def evaluate(time_price, fuel_price=0.0):
        nonlocal best, passes
        passes += 1
        stage.advance(passes)
        totals, decisions = policy.backward(time_price, fuel_price, stations.advance)
        priced, elapsed, fuel, worst_fuel = totals
        if not np.isfinite(priced):
            return None
        base = priced - time_price * elapsed - fuel_price * fuel
        late = max(0.0, (elapsed - goal) / goal) if goal else 0.0
        score = base + 5 * late**2
        if elapsed <= limit + 1e-8 and worst_fuel <= fuel_budget + 1e-8:
            if best is None or score < best[0]:
                best = score, elapsed, fuel, decisions, time_price, fuel_price
        return elapsed, 10 * late / goal if goal else 0.0, worst_fuel

    def price_time(fuel_price):
        first = evaluate(0, fuel_price)
        if first is None or (first[0] <= limit and first[1] == 0):
            return first
        low, high = 0.0, 1e-3
        for _ in range(20):
            result = evaluate(high, fuel_price)
            if result[0] <= limit and high >= result[1]:
                break
            low, high = high, high * 2
        else:
            return result
        for _ in range(20):
            mid = (low + high) / 2
            result = evaluate(mid, fuel_price)
            if result[0] > limit or mid < result[1]:
                low = mid
            else:
                high = mid
        return result

    first = price_time(0.0)
    if best is None and first is not None and first[2] > fuel_budget:
        for price in (0.1, 1.0, 10.0, 100.0, 1000.0):
            price_time(price)
            if best is not None:
                break
    stage.finish()
    stations.finish()
    return best, first
