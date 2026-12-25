"""The layered riding graph and the pricing shared by the light policies."""

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np

from .progress import ProgressCallback, StageProgress

if TYPE_CHECKING:
    from .cycle_policy import CyclePolicy

PRICE_PASSES = 256
PRICE_STEPS = 30  # most passes for one fuel price
PRICE_PRECISION = 1e-3  # share of the price
MIN_PRICE_GAP = 1e-4  # score per second

# The edges from one station to another: ids, tail and head states sorted by
# tail, the distinct tails and where each one starts.
EdgeGroup = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]


def group_edges(ids: np.ndarray, tail: np.ndarray, head: np.ndarray) -> EdgeGroup:
    unique, start = np.unique(tail, return_index=True)
    return ids, tail, head, unique, start


@dataclass(frozen=True, slots=True)
class Signal:
    reveal: int
    station: int
    probability: float
    wait_s: float


@dataclass
class PolicyGraph:
    """Route edges grouped by the stations they join.

    ``stopped`` marks the states at rest. ``open_launch`` selects the
    same-station edges still allowed at a light that shows green.
    """

    edges: Any
    size: int
    source: int
    sink: int
    stopped: np.ndarray
    open_launch: Callable[[np.ndarray, np.ndarray], np.ndarray] | None = None
    layers: list[dict[int, EdgeGroup]] = field(init=False)

    def __post_init__(self):
        edges, size = self.edges, self.size
        self.layers = []
        offsets = np.searchsorted(edges.tails // size, np.arange(self.count + 1))
        for left, right in zip(offsets, offsets[1:]):
            ids = np.arange(left, right, dtype=np.int32)
            joined = edges.heads[ids] // size
            layer = {}
            for dest in np.unique(joined):
                group = ids[joined == dest]
                group = group[np.argsort(edges.tails[group] % size, kind="stable")]
                layer[int(dest)] = group_edges(
                    group, edges.tails[group] % size, edges.heads[group] % size
                )
            self.layers.append(layer)

    @property
    def count(self) -> int:
        return self.sink // self.size


def improve(
    group: EdgeGroup,
    onward: np.ndarray,
    price: np.ndarray,
    totals: np.ndarray,
    chosen: np.ndarray,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Keep the cheapest edge of each tail state where it beats the best so far.

    ``onward`` holds the continuation of each edge of the group. Returns the
    improved states and their edges, or None when nothing improved.
    """
    ids, tail, _, unique, start = group
    candidate = price[ids] + onward[0]
    minima = np.minimum.reduceat(candidate, start)
    improving = minima < totals[0, unique]
    if not improving.any():
        return None
    origin = unique[improving]
    threshold = np.full(totals.shape[1], np.inf)
    threshold[origin] = minima[improving]
    keep = np.isfinite(candidate) & (candidate == threshold[tail])
    # The first of several equally cheap edges wins.
    best = np.full(totals.shape[1], np.iinfo(np.int32).max, dtype=np.int32)
    np.minimum.at(best, tail[keep], np.flatnonzero(keep))
    selected = best[origin]
    totals[:, origin] = onward[:, selected]
    totals[0, origin] = candidate[selected]
    chosen[origin] = ids[selected]
    return origin, ids[selected]


def price_policy(
    policy: "CyclePolicy",
    limit: float,
    fuel_budget: float,
    goal: float | None,
    progress: ProgressCallback | None = None,
    prices: tuple[float, float] = (0.0, 0.0),
) -> tuple[tuple | None, tuple | None]:
    """Bracket the expected-time constraint and the marginal lateness cost.

    ``prices`` of time and fuel that suited a similar policy narrow the search.
    """
    best = None
    stage = StageProgress(progress, "pricing", PRICE_PASSES)
    stations = StageProgress(progress, "policy", policy.count)
    passes = 0

    def evaluate(time_price: float, fuel_price: float) -> tuple | None:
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

    def price_time(fuel_price: float, price=0.0) -> tuple | None:
        """The time price that equals the marginal lateness cost it leads to.

        A higher price gives a faster trip and so a lower marginal cost.
        """
        low, high = 0.0, np.inf
        for _ in range(PRICE_STEPS):
            result = evaluate(price, fuel_price)
            if result is None:
                return None
            elapsed, marginal, _ = result
            if elapsed <= limit and price >= marginal:
                low, high = max(low, marginal), price
            else:
                low = price
            if np.isinf(high):
                price = max(marginal, 2 * price, 1e-3)
            elif high - low <= max(PRICE_PRECISION * high, MIN_PRICE_GAP):
                break
            else:
                price = (low + high) / 2
        return result

    time_price, fuel_price = prices
    first = price_time(fuel_price, time_price)
    if best is None and first is not None and first[2] > fuel_budget:
        for price in (0.1, 1.0, 10.0, 100.0, 1000.0):
            price_time(price)
            if best is not None:
                break
    stage.finish()
    stations.finish()
    return best, first
