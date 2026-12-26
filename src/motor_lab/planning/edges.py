"""The pieces every route graph is made of."""

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from ..physics.forces import Loads
from ..road import Band

# Start and end speeds, then their positions on the speed grid.
SpeedPairs = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]


class GridTooLarge(ValueError):
    """The route graph would exceed the transition limit."""


@dataclass(frozen=True, slots=True)
class Edges:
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
        return Edges(*(getattr(self, name)[selection] for name in EDGE_TYPES))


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
        *[
            np.concatenate([getattr(block, name) for block in blocks]).astype(
                kind, copy=False
            )
            for name, kind in EDGE_TYPES.items()
        ]
    )


@dataclass(frozen=True, slots=True)
class Moves:
    """Speed changes over one interval, and what the road asks of each."""

    v0: np.ndarray
    v1: np.ndarray
    rows: np.ndarray  # positions of v0 and v1 on the speed grid
    cols: np.ndarray
    acceleration: np.ndarray
    force: np.ndarray  # push the wheels must give, negative to slow down
    traction: np.ndarray
    front: np.ndarray
    duration: np.ndarray
    allowed: np.ndarray
    base_cost: np.ndarray  # everything but fuel, brakes and engine use
    brake_capacity: float
    capacity: np.ndarray  # grip left in a curve; infinite on a straight
