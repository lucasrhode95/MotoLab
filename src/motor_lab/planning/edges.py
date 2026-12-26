"""The pieces every route graph is made of."""

from collections.abc import Sequence
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from ..compiled import compiled, formula
from ..physics.forces import Loads
from ..road import Band


class GridTooLarge(ValueError):
    """The route graph would exceed the transition limit."""


class Edges(NamedTuple):
    """Moves between nodes of the graph. A negative span ends a glide in gear."""

    tails: np.ndarray
    heads: np.ndarray
    costs: np.ndarray
    time_s: np.ndarray
    fuel_kg: np.ndarray
    load: np.ndarray
    brake_n: np.ndarray
    drive_n: np.ndarray
    span: np.ndarray

    def take(self, selection: np.ndarray | slice) -> "Edges":
        return Edges(*(values[selection] for values in self))


# Distances along a plan and the speeds there.
Profile = tuple[np.ndarray, np.ndarray]


@dataclass(frozen=True, slots=True)
class Corridor:
    """Speeds near plans already found, the only ones a finer grid looks at."""

    plans: Sequence[Profile]
    margin: float  # m/s either side of each plan

    def allows(self, stations: Sequence[float], speeds: np.ndarray) -> np.ndarray:
        """Which speeds are inside, by station."""
        inside = np.zeros((len(stations), len(speeds)), dtype=bool)
        for distances, planned in self.plans:
            # Speed squared is linear in distance at constant acceleration.
            centre = np.sqrt(np.interp(stations, distances, planned**2))
            inside |= abs(speeds - centre[:, None]) <= self.margin + 1e-9
        return inside


def free_edges(tails: np.ndarray, heads: np.ndarray, span: int = 0) -> Edges:
    """Changes of state that take no time and no fuel."""
    zeros = np.zeros(len(tails))
    return Edges(tails, heads, zeros, zeros, zeros, zeros, zeros, zeros, zeros + span)


@dataclass(frozen=True, slots=True)
class State:
    """Speed and gear at one end of a stretch. A negative gear means declutched."""

    speed_mps: float
    gear: int


# Where a stretch of a longer route must begin and end. None leaves it free.
Ends = tuple[State | None, State | None]
WHOLE_ROUTE: Ends = (None, None)


@dataclass(frozen=True, slots=True)
class Wait:
    """Time stopped at an event, and the fuel it burns."""

    seconds: float
    fuel_kg: float
    engine_off: bool


@dataclass(frozen=True, slots=True)
class Interval:
    """The road between two stations. Equal intervals share their edges."""

    length_m: float
    loads: Loads  # of the vehicle standing still
    headwind_mps: float
    band: Band | None  # speed targets
    ends_route: bool
    stops: bool  # a stop sign or a planned stop at the end
    wait: Wait | None  # the stop at the start
    curvature_per_m: float
    grip_scale: float  # share of the dry grip
    burn: float  # fuel burned for each unit a warm engine would burn


@dataclass(frozen=True, slots=True)
class ShiftPhase:
    """One interval of a gear change that crosses several of them."""

    click_at_s: float | None = None
    sync_s: float = 0.0
    heat_j: float = 0.0
    locks_at_s: float | None = None  # when the clutch closes, if it does here
    # Free engine speed over the open part. Only for shifts from gear to gear:
    # a glide idles instead.
    crank_rpm: tuple[float, float] | None = None


@dataclass(frozen=True, slots=True)
class PlanRow:
    """One control interval of a plan. A negative gear means declutched.

    ``time_s`` and ``fuel_kg`` include the wait at the start of the interval.
    """

    index: int
    v0: float
    v1: float
    previous_gear: int
    gear: int
    time_s: float
    fuel_kg: float
    load: float
    brake_n: float
    drive_n: float
    phase: ShiftPhase | None = None


@dataclass(frozen=True, slots=True)
class EngineTrace:
    """What the engine, clutch and gears do over one interval of a plan."""

    gear: int
    clutch: bool  # engine locked to the gearbox by the clutch or the converter
    shifting: bool  # clutch open, on the way to another gear
    rpm: float
    points: list[tuple[float, float, bool]]  # time, engine speed, locked
    shifts: list[tuple[float, int]]  # time and new gear
    slip_s: float  # clutch or converter slipping
    slip_j: float
    hold_s: float = 0.0  # the vehicle still stands while the engine spins up
    launch_rpm: float | None = None


EDGE_TYPES = {
    "tails": np.int32,
    "heads": np.int32,
    "costs": np.float64,
    "time_s": np.float64,
    "fuel_kg": np.float64,
    "load": np.float32,
    "brake_n": np.float64,
    "drive_n": np.float64,
    "span": np.int16,
}


def join_edges(blocks: Sequence[Edges]) -> Edges:
    return Edges(
        *(
            np.concatenate(columns).astype(kind, copy=False)
            for columns, kind in zip(zip(*blocks), EDGE_TYPES.values())
        )
    )


@compiled
def edge_room(size: int) -> Edges:
    """Room for new edges, to fill with ``put``."""
    return Edges(
        np.empty(size, np.int32),
        np.empty(size, np.int32),
        np.empty(size),
        np.empty(size),
        np.empty(size),
        np.empty(size, np.float32),
        np.empty(size),
        np.empty(size),
        np.empty(size, np.int16),
    )


@compiled
def first_edges(edges: Edges, count: int, size: int) -> Edges:
    """The first ``count`` edges, in room for ``size``."""
    copy = edge_room(size)
    copy.tails[:count] = edges.tails[:count]
    copy.heads[:count] = edges.heads[:count]
    copy.costs[:count] = edges.costs[:count]
    copy.time_s[:count] = edges.time_s[:count]
    copy.fuel_kg[:count] = edges.fuel_kg[:count]
    copy.load[:count] = edges.load[:count]
    copy.brake_n[:count] = edges.brake_n[:count]
    copy.drive_n[:count] = edges.drive_n[:count]
    copy.span[:count] = edges.span[:count]
    return copy


@formula
def put(
    edges: Edges,
    at: int,
    tail: int,
    head: int,
    cost: float,
    time_s: float,
    fuel_kg: float,
    load: float,
    brake_n: float,
    drive_n: float,
    span: int,
) -> int:
    """Write an edge and return the position of the next one."""
    edges.tails[at] = tail
    edges.heads[at] = head
    edges.costs[at] = cost
    edges.time_s[at] = time_s
    edges.fuel_kg[at] = fuel_kg
    edges.load[at] = load
    edges.brake_n[at] = brake_n
    edges.drive_n[at] = drive_n
    edges.span[at] = span
    return at + 1
