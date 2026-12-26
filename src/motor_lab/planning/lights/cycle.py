"""Discretized observations of a green–amber–red cycle."""

from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

from ...units import Numeric

GREEN, AMBER, RED, AMBER_GO = range(4)
COLOURS = ("green", "amber", "red", "amber")


def amber_seconds(limit_mps: float | None) -> float:
    """Use the route's authored maximum as the proxy for its posted limit."""
    if limit_mps is None or limit_mps <= 40 / 3.6:
        return 3
    return 4 if limit_mps <= 60 / 3.6 else 5


def amber_decision(
    distance: Numeric, speed: Numeric, remaining_s: float, deceleration: float
) -> tuple[Numeric, Numeric]:
    """Return whether to proceed, with a separate flag for an impossible approach."""
    can_stop = speed**2 <= 2 * deceleration * distance + 1e-9
    can_clear = distance < speed * remaining_s - 1e-9
    return np.logical_not(can_stop) & can_clear, can_stop | can_clear


@dataclass(frozen=True, slots=True)
class Clock:
    colour: int
    remaining: int
    known: bool

    @property
    def phase(self) -> int:
        return AMBER if self.colour == AMBER_GO else self.colour

    def residuals(self) -> Sequence[int]:
        if self.known:
            return (self.remaining,)
        return range(1, self.remaining + 1)


@dataclass(frozen=True, slots=True)
class Cycle:
    seconds: tuple[float, float, float]
    bucket_s: float
    countdown: bool
    ticks: tuple[int, int, int] = field(init=False)

    def __post_init__(self):
        object.__setattr__(
            self,
            "ticks",
            tuple(max(1, round(duration / self.bucket_s)) for duration in self.seconds),
        )

    def observations(self) -> Iterator[Clock]:
        """Every clock state, in the order ``cycle_kernel`` stores them."""
        for colour, length in enumerate(self.ticks):
            modes = (AMBER, AMBER_GO) if colour == AMBER else (colour,)
            for mode in modes:
                for known in (True,) if self.countdown else (True, False):
                    for remaining in range(1, length + 1):
                        yield Clock(mode, remaining, known)

    def initial(self) -> Iterator[tuple[Clock, float]]:
        cycle_time = sum(self.seconds)
        for colour, (duration, ticks) in enumerate(
            zip(self.seconds, self.ticks, strict=True)
        ):
            probability = duration / cycle_time
            if self.countdown:
                for remaining in range(1, ticks + 1):
                    yield Clock(colour, remaining, True), probability / ticks
            else:
                yield Clock(colour, ticks, False), probability

    def phase_seconds(self, phase: int, ticks: float) -> float:
        return ticks * self.seconds[phase] / self.ticks[phase]

    @lru_cache(maxsize=8192)
    def waits(self, clock: Clock) -> tuple[float, ...]:
        if clock.colour not in (RED, AMBER):
            return (0.0,)
        red_after_amber = self.seconds[RED] if clock.colour == AMBER else 0.0
        # A bucket represents the middle of its possible residual interval.
        return tuple(
            red_after_amber + self.phase_seconds(clock.phase, left - 0.5)
            for left in clock.residuals()
        )


@dataclass(frozen=True, slots=True)
class Advance:
    clock: Clock
    probability: float
    changes: tuple[tuple[int, int], ...] = ()


@lru_cache(maxsize=32768)
def advance(cycle: Cycle, clock: Clock, elapsed: int) -> tuple[Advance, ...]:
    """Condition on surviving the elapsed buckets or observing a phase change."""
    phases = cycle.ticks
    support = clock.residuals()
    remaining_count = len(support)
    result = []
    unchanged = max(0, clock.remaining - elapsed)
    if unchanged:
        result.append(
            Advance(
                Clock(clock.colour, unchanged, clock.known),
                1 if clock.known else unchanged / remaining_count,
            )
        )
    for residual in support:
        if residual > elapsed:
            break
        colour, passed = (clock.phase + 1) % 3, residual
        changes = [(passed, colour)]
        while passed + phases[colour] <= elapsed:
            passed += phases[colour]
            colour = (colour + 1) % 3
            changes.append((passed, colour))
        result.append(
            Advance(
                Clock(colour, phases[colour] - (elapsed - passed), True),
                1 / remaining_count,
                tuple(changes),
            )
        )
    return tuple(result)
