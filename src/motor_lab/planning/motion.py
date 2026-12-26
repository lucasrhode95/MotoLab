"""What the road and tyres allow over one interval, whatever drives the wheels."""

from math import inf, sqrt
from typing import NamedTuple

import numpy as np

from ..compiled import formula
from ..physics.engine import EngineFigures
from ..physics.forces import Axles, drive_limits
from .score import Score, corner_cost, time_cost, tracking_cost

CORNER_GRIP_LIMIT = 0.80
STOP_SPEED = 0.35
# Longest edge that holds the throttle closed or fully open, in control
# intervals. Motion is exact inside it, so speed-grid rounding happens once.
GLIDE_SEGMENTS = 12


class Machine(NamedTuple):
    """A loaded vehicle, as the formulas see it.

    Modes are gears. Mode 0 is declutched: its ratio only keeps arithmetic finite.
    """

    engine: EngineFigures
    score: Score
    axles: Axles
    mass: float
    # Wheels always turn with the road. The engine's inertia comes on top,
    # through its torque, while it is coupled.
    inertial_mass: float
    crank_inertia: float
    ratios: np.ndarray  # push on the road for one unit of torque, by mode
    rpm_factors: np.ndarray  # engine speed at 1 m/s, by mode
    efficiency: float
    drag_nm: float
    drag_nm_per_krpm: float
    redline: float
    limiter_range: float
    pull_rpm: float
    clutch_limit: float
    strongest_push: float  # more newtons than the driveline can ever give
    # Limits of the run.
    edge_time_limit: float
    finish_stopped: bool
    finish_min: float
    launch_max_accel: float


class Road(NamedTuple):
    """The road between every two stations, one array per property."""

    length: np.ndarray
    headwind: np.ndarray
    density: np.ndarray
    resist: np.ndarray  # slope and rolling
    grade: np.ndarray
    drag: np.ndarray  # newtons at an air speed of 1 m/s
    normal: np.ndarray
    grip_scale: np.ndarray  # share of the dry grip
    grip: np.ndarray
    brake_capacity: np.ndarray
    curvature: np.ndarray
    burn: np.ndarray  # fuel burned for each unit a warm engine would burn
    idle_flow: np.ndarray
    wait_s: np.ndarray  # the stop at the start, and its fuel
    wait_kg: np.ndarray
    ends: np.ndarray  # the route, or at a stop
    stops: np.ndarray
    # Speed targets. A missing average is NaN and a missing maximum infinite.
    banded: np.ndarray
    lower: np.ndarray
    target: np.ndarray
    upper: np.ndarray


class Grid(NamedTuple):
    """The nodes of the graph: a station, a mode and a speed."""

    speeds: np.ndarray
    allowed: np.ndarray  # by station and speed
    possible_stop: np.ndarray  # by station: a light may stand there
    boundary: np.ndarray  # by station: no glide passes it
    gear_count: int
    layer_size: int


class Move(NamedTuple):
    """A speed change over one interval, and what the road asks for it."""

    allowed: bool
    acceleration: float
    force: float  # push the wheels must give, negative to slow down
    traction: float
    front: float
    duration: float
    base_cost: float  # everything but fuel, brakes and engine use
    capacity: float  # grip left in a curve; infinite on a straight


IMPOSSIBLE = Move(False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@formula
def road_force(
    car: Machine, road: Road, i: int, v0: float, v1: float
) -> tuple[float, float, float, float]:
    """Mean speed, seconds, acceleration and the push the road asks for."""
    mean = (v0 + v1) / 2
    acceleration = (v1**2 - v0**2) / (2 * road.length[i])
    air = mean + road.headwind[i]
    force = (
        car.inertial_mass * acceleration
        + road.resist[i]
        + road.drag[i] * air * abs(air)
    )
    return mean, road.length[i] / max(mean, 1e-9), acceleration, force


@formula
def governor(car: Machine, rpm: float) -> float:
    """Share of the full torque the rev limiter lets through."""
    return min(max((car.redline - rpm) / car.limiter_range, 0.0), 1.0)


@formula
def corner_load(
    mass: float, v0: float, v1: float, curvature: float, grip: float
) -> tuple[float, float]:
    """Sideways acceleration and the share of the grip it takes."""
    acceleration = max(v0, v1) ** 2 * curvature
    return acceleration, mass * acceleration / grip


@formula
def corner_force_limit(share: float, grip: float) -> float:
    """Newtons left for driving and braking in a curve, or -1 if it is too fast."""
    remaining = CORNER_GRIP_LIMIT**2 - share**2
    return grip * sqrt(remaining) if remaining >= 0 else -1.0


@formula
def band_cost(
    car: Machine, road: Road, i: int, v0: float, v1: float, duration: float
) -> float:
    """Penalty for missing the speed targets, in weighted seconds."""
    if not road.banded[i]:
        return 0.0
    band = road.lower[i], road.target[i], road.upper[i]
    return tracking_cost(car.score, v0, v1, duration, *band)


@formula
def may_arrive(car: Machine, grid: Grid, road: Road, i: int, speed: float) -> bool:
    """Whether an interval may end at this speed of the grid."""
    if road.stops[i] or (road.ends[i] and car.finish_stopped):
        return speed == STOP_SPEED
    if road.ends[i]:
        return speed >= car.finish_min - 1e-8
    return speed >= 1 or (grid.possible_stop[i + 1] and speed == STOP_SPEED)


@formula
def move_between(car: Machine, road: Road, i: int, v0: float, v1: float) -> Move:
    """The speed change from ``v0`` to ``v1``, if road and tyres allow it."""
    if v0 + v1 <= 0 or (v1 <= 0 and not road.ends[i]):
        return IMPOSSIBLE
    if road.stops[i] or (road.ends[i] and car.finish_stopped):
        if v1 != STOP_SPEED:
            return IMPOSSIBLE
    elif road.ends[i] and v1 < car.finish_min - 1e-8:
        return IMPOSSIBLE
    _, duration, acceleration, force = road_force(car, road, i, v0, v1)
    if (
        force < -road.brake_capacity[i]
        or duration + road.wait_s[i] > car.edge_time_limit
    ):
        return IMPOSSIBLE
    traction, front = drive_limits(
        car.axles, road.normal[i], road.grade[i], car.mass, acceleration
    )
    traction *= road.grip_scale[i]
    if force > min(traction, car.strongest_push) + 1e-6:
        return IMPOSSIBLE
    cost, capacity = 0.0, inf
    if road.curvature[i]:
        _, share = corner_load(car.mass, v0, v1, road.curvature[i], road.grip[i])
        capacity = corner_force_limit(share, road.grip[i])
        if abs(force) > capacity:
            return IMPOSSIBLE
        traction = min(traction, capacity)
        cost = corner_cost(car.score, share, duration)
    cost += time_cost(car.score, duration, band_cost(car, road, i, v0, v1, duration))
    return Move(True, acceleration, force, traction, front, duration, cost, capacity)


@formula
def tyres_hold(
    car: Machine,
    road: Road,
    i: int,
    v0: float,
    v1: float,
    mode: int,
    drive: float,
    brake: float,
) -> bool:
    """Whether tyres and clutch carry these forces."""
    acceleration = (v1**2 - v0**2) / (2 * road.length[i])
    traction, front = drive_limits(
        car.axles, road.normal[i], road.grade[i], car.mass, acceleration
    )
    if drive > 0 and (drive > traction * road.grip_scale[i] or front < 0):
        return False
    efficiency = car.efficiency
    torque = drive * (1 / efficiency if drive >= 0 else efficiency) / car.ratios[mode]
    if abs(torque) > car.clutch_limit:
        return False
    if not road.curvature[i]:
        return True
    _, share = corner_load(car.mass, v0, v1, road.curvature[i], road.grip[i])
    return abs(drive - brake) <= corner_force_limit(share, road.grip[i])
