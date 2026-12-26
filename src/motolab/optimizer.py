"""Route-wide optimal control delegated to compiled graph and MIP solvers."""

from base64 import b64decode, b64encode
from bisect import bisect_left, bisect_right
from collections.abc import Iterator, Sequence
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
from gzip import compress, decompress
from json import dumps, loads
from math import ceil, sqrt
from typing import Any

import numpy as np

from .cycle_policy import CyclePolicy, TimedSignal, choose_cycles
from .domain import (
    RPM_TO_RAD_S,
    Band,
    LocalRoad,
    Numeric,
    Route,
    RouteEvent,
    RouteLookup,
    Settings,
    Vehicle,
)
from .mesh import REFERENCE_SPEED_STEP, distance_mesh, grid_route
from .physics import (
    EngineModel,
    G,
    Loads,
    TorqueCurve,
    clamp,
    drive_limits,
    estimate_curve,
    gearbox_drag,
    overall_ratios,
    road_loads,
    rpm_per_mps,
)
from .progress import ProgressCallback, StageProgress
from .signal_cycle import Cycle, amber_seconds
from .signal_policy import PolicyGraph, Signal, price_policy
from .solver_adapter import PathProblem, PathSolution, solve_path

MODEL_VERSION = "spatial-physics-v9"
OPTIMIZER_VERSION = "spatial-path-v20"
SHIFT_COST_S = 0.25
MIN_ENGAGED_S = 0.35  # drive left in an interval that holds a whole gear shift
BRAKE_THRESHOLDS = {"economy": 0.25, "balanced": 0.30, "performance": 0.50}
BRAKE_PENALTY_WEIGHT = 20.0
CORNER_THRESHOLDS = {"economy": 0.25, "balanced": 0.30, "performance": 0.45}
CORNER_GRIP_LIMIT = 0.80
CORNER_PENALTY_WEIGHT = 20.0
REV_PENALTY_WEIGHT = 20.0
LUG_PENALTY_WEIGHT = 20.0
# Hesitation seconds are charged like travel seconds in every objective.
TIP_IN_WEIGHT = 1.0
STOP_SPEED = 0.35
LAUNCH_GRID_SPEED = 4.0  # m/s. Below this the speed grid always stays fine.
MAX_TRANSITIONS = 8_000_000
MAX_SPEED_STEP = 4.0  # m/s. Coarsest grid tried automatically for long routes.
# After the whole grid, passes with finer steps look only near the best plan.
FINEST_SPEED_STEP = 0.0625  # m/s
FINEST_LIGHT_STEP = 0.125  # m/s. Routes with lights gain little beyond this.
STEP_DIVISION = 4  # how much finer each pass may be than the one before
CORRIDOR_TRIPS = 200  # sampled trips that mark where to look on routes with lights
MIN_CORRIDOR = 0.75  # m/s
CORRIDOR_STEPS = 3  # steps of the previous grid kept on either side of its plan
# Longest edge that holds the throttle closed or fully open, in control
# intervals. Motion is exact inside it, so speed-grid rounding happens once.
GLIDE_SEGMENTS = 12

# Seed, edge ids, stops (station, seconds, fuel, engine off), lights and score.
SampledTrip = tuple[int, np.ndarray, list, list, float]


def signal_probability(event: RouteEvent, settings: Settings) -> float:
    if event.probability_closed is not None:
        return event.probability_closed
    return 1 - (event.green_share or settings.traffic_light_green_share)


def _signal_wait(event: RouteEvent, settings: Settings) -> float:
    if event.wait_s is not None:
        return event.wait_s
    if event.cycle_s is not None:
        share = event.green_share or settings.traffic_light_green_share
        return event.cycle_s * (1 - share) / 2
    return settings.traffic_light_wait_s


def _fixed_wait(event: RouteEvent, settings: Settings) -> float:
    """Seconds stopped at an event that always stops the vehicle."""
    if event.kind == "traffic_light":
        return _signal_wait(event, settings)
    return settings.stop_sign_wait_s if event.wait_s is None else event.wait_s


def light_phases(
    event: RouteEvent, settings: Settings, limit_mps: float | None
) -> tuple[float, float, float]:
    """Green, amber and red seconds of a light's cycle."""
    cycle = event.cycle_s or settings.traffic_light_cycle_s
    share = event.green_share or settings.traffic_light_green_share
    amber = event.amber_s or amber_seconds(limit_mps)
    green = share * cycle
    red = cycle - green - amber
    if green < 5 or red < 5:
        raise ValueError(
            f"The light at {event.distance_m:g} m needs at least 5 s of green and "
            f"5 s of red; it has {green:.1f} s and {red:.1f} s"
        )
    return green, amber, red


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


def _free_edges(tails: np.ndarray, heads: np.ndarray, span: int = 0) -> Edges:
    """Changes of state that take no time and no fuel."""
    zeros = np.zeros(len(tails))
    return Edges(tails, heads, zeros, zeros, zeros, zeros, zeros, zeros, zeros + span)


@dataclass(frozen=True, slots=True)
class Wait:
    """Time stopped at an event, and the fuel it burns."""

    seconds: float
    fuel_kg: float
    engine_off: bool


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


def _join_edges(blocks: Sequence[Edges]) -> Edges:
    return Edges(
        *[
            np.concatenate([getattr(block, name) for block in blocks]).astype(
                kind, copy=False
            )
            for name, kind in EDGE_TYPES.items()
        ]
    )


def _positive_moments(a: Numeric, b: Numeric) -> tuple[Numeric, Numeric]:
    """Mean and mean square of the positive part of a linear interval."""
    low, high = np.minimum(a, b), np.maximum(a, b)
    first, last = np.maximum(low, 0), np.maximum(high, 0)
    portion = np.divide(
        last, high - low, out=np.ones_like(last), where=(low < 0) & (high > 0)
    )
    return portion * (first + last) / 2, portion * (
        first**2 + first * last + last**2
    ) / 3


@dataclass(slots=True)
class Tracking:
    below_s: float = 0.0
    above_s: float = 0.0
    max_below_mps: float = 0.0
    max_above_mps: float = 0.0
    below_integral: float = 0.0
    above_integral: float = 0.0
    tracking_integral: float = 0.0

    def add(self, band: Band, start_speed: float, end_speed: float, dt: float) -> None:
        minimum, average, maximum = band
        cuts = [0.0, 1.0]
        if start_speed != end_speed:
            cuts += sorted(
                (speed - start_speed) / (end_speed - start_speed)
                for speed in (minimum, maximum)
                if min(start_speed, end_speed) < speed < max(start_speed, end_speed)
            )
            cuts.sort()
        for a, b in zip(cuts, cuts[1:]):
            v0, v1 = (start_speed + x * (end_speed - start_speed) for x in (a, b))
            span = (b - a) * dt
            below = (max(0, minimum - v0), max(0, minimum - v1))
            above = (max(0, v0 - maximum), max(0, v1 - maximum))
            deviations = (
                (0.0, 0.0)
                if average is None
                else (
                    clamp(v0, minimum, maximum) - average,
                    clamp(v1, minimum, maximum) - average,
                )
            )
            for distances, integral in (
                (below, "below_integral"),
                (above, "above_integral"),
                (deviations, "tracking_integral"),
            ):
                left, right = (distance / 10 for distance in distances)
                setattr(
                    self,
                    integral,
                    getattr(self, integral)
                    + span * (left**2 + left * right + right**2) / 3,
                )
            if max(below) > 1e-9:
                self.below_s += span
            if max(above) > 1e-9:
                self.above_s += span
            self.max_below_mps = max(self.max_below_mps, *below)
            self.max_above_mps = max(self.max_above_mps, *above)


class RouteModel:
    """Layered speed graph over route stations.

    Each layer records speed, selected gear, and clutch state. Shifts step
    through the gearbox and each click consumes time.
    """

    def __init__(
        self,
        route: Route,
        vehicle: Vehicle,
        settings: Settings,
        curve: TorqueCurve,
        grid_scale: float = 1.0,
        signals: Sequence[RouteEvent] = (),
        corridor: Corridor | None = None,
    ):
        self.route = RouteLookup(route)
        self.vehicle = vehicle
        self.settings = settings
        self.grid_scale = grid_scale
        self.curve = curve
        self.engine = EngineModel(vehicle.engine, curve, vehicle.fuel)
        self.crank_inertia = vehicle.engine.crank_inertia_kg_m2
        self.clutch_torque_limit = vehicle.drivetrain.clutch_capacity_nm
        self.ratios = overall_ratios(vehicle)
        self.rpm_factors = rpm_per_mps(vehicle)
        fuel_l = settings.fuel_in_tank_l(vehicle)
        fuel_mass = (fuel_l or 0) * vehicle.fuel.density_kg_l
        self.initial_fuel = float("inf") if fuel_l is None else fuel_mass
        self.mass = vehicle.mass_kg(fuel_mass, settings.payload_kg)
        # Wheels always turn with the road; the engine's inertia is added
        # through its torque while the clutch is engaged.
        self.inertial_mass = self.mass + vehicle.wheel_mass_kg()
        idle, redline = vehicle.engine.idle_rpm, vehicle.engine.redline_rpm
        peak_rpm = max(curve.points, key=lambda point: point.torque_nm).rpm
        launch_cap = min(redline * 0.92, max(1.2 * idle, peak_rpm))
        launch_cap = max(idle, launch_cap)
        self.launch_rpms = tuple(
            sorted(
                {
                    launch_cap,
                    *(min(idle * ratio, launch_cap) for ratio in (1.2, 1.5, 2, 3)),
                }
            )
        )
        self.targets = settings.use_speed_targets and self.route.has_speed
        # Optional soft arrival target, in every objective. Arriving later adds a
        # dimensionless penalty of 5 * (lateness / target)^2; it is never a limit.
        self.goal = route.time_goal_s
        self.initial_gear = next(
            (
                i
                for i, f in enumerate(self.rpm_factors, 1)
                if settings.start_speed_mps * f <= vehicle.engine.redline_rpm * 0.8
            ),
            len(self.ratios),
        )
        self.time_scale = self.route.length / 14
        self.fuel_scale = self.route.length * 0.000025 * self.vehicle.fuel.density_kg_l
        weights = {
            "economy": (1, 0),
            "performance": (0, 1),
            "balanced": (self.settings.fuel_weight, 1 - self.settings.fuel_weight),
        }
        self.fuel_weight, self.time_weight = weights[self.settings.objective]
        self.brake_threshold = BRAKE_THRESHOLDS[settings.objective]
        self.corner_threshold = CORNER_THRESHOLDS[settings.objective]
        if settings.brake_threshold is not None:
            self.brake_threshold = settings.brake_threshold
        if settings.corner_threshold is not None:
            self.corner_threshold = settings.corner_threshold
        system = vehicle.engine.fuel_system
        rated_rpm = (
            vehicle.engine.peak_power.rpm
            if vehicle.engine.peak_power
            else max(curve.points, key=lambda p: p.torque_nm * p.rpm).rpm
        )
        fraction = settings.lug_ceiling_fraction
        if fraction is None:
            fraction = system.lug_ceiling_fraction
        self.lug_ceiling = idle + fraction * max(0.0, rated_rpm - idle)
        self.clutch_penalty = (
            settings.clutch_penalty_ml / 1000 * vehicle.fuel.density_kg_l
        )
        powered_limit = redline / self.rpm_factors[-1]
        acceleration = (
            curve.max_torque_nm
            * self.ratios[0]
            * vehicle.drivetrain.efficiency
            / (vehicle.chassis.wheel_radius_m * self.inertial_mass)
        )
        reveal_distances = [
            max(0.0, event.distance_m - settings.event_visibility_m)
            for event in signals
        ]
        self.stations, self.interval_budget, self.minimum_intervals = distance_mesh(
            self.route,
            settings,
            acceleration,
            vehicle.chassis.brake_limit_mps2,
            MAX_TRANSITIONS,
            max(
                1,
                ceil(
                    (2 * corridor.margin if corridor else powered_limit)
                    / settings.speed_step_mps
                ),
            )
            ** 2
            * len(self.ratios)
            * 2,
            grid_scale,
            tuple(event.distance_m for event in signals),
        )
        station_by_distance = {distance: i for i, distance in enumerate(self.stations)}
        signal_stations = [station_by_distance[event.distance_m] for event in signals]
        self.signal_stations = set(signal_stations)
        self.finish_band = (
            self.route.band_at((self.stations[-2] + self.stations[-1]) / 2)
            if self.targets
            else None
        )
        self.finish_min = max(
            self.finish_band[0]
            if self.finish_band and self.finish_band[0] > 0
            else 1.0,
            settings.start_speed_mps if settings.finish == "start_speed" else 0.0,
        )
        # The powered region ends at the highest gear's redline. Add an
        # unpowered region where downhill and wind can carry speed above it.
        coast_limit = powered_limit
        for distance in self.stations:
            road = self.route.at(distance)
            loads = road_loads(road, self.vehicle, 0, self.mass)
            equilibrium = (
                sqrt(
                    max(0, -2 * (loads.grade_n + loads.rolling_n))
                    / (loads.density * self.vehicle.chassis.drag_area_m2)
                )
                - road.headwind_mps
            )
            coast_limit = max(coast_limit, equilibrium)
        speed_step = settings.speed_step_mps
        # A launch needs small steps whatever the cruising grid is: its first
        # intervals are too short to gain more.
        launch_step = min(speed_step, REFERENCE_SPEED_STEP)
        powered_speeds = np.r_[
            np.arange(0, min(LAUNCH_GRID_SPEED, powered_limit), launch_step),
            np.arange(0, powered_limit, speed_step),
        ]
        coast_speeds = np.linspace(
            powered_limit,
            coast_limit,
            min(24, ceil((coast_limit - powered_limit) / speed_step) + 1),
        )
        extras = [self.settings.start_speed_mps, STOP_SPEED, *coast_speeds]
        if self.finish_band:
            extras.append(self.finish_band[0])
        regular_speeds = np.unique(np.round(np.r_[powered_speeds, extras], 9))
        self.submeter_launch = (
            self.settings.start_speed_mps == 0
            and self.settings.step_min_m == 0.5
            and self.stations[:3] == [0, 0.5, 1]
        )
        if self.submeter_launch:
            # v² is proportional to distance during constant acceleration.
            # Include intermediate speeds corresponding to the 1 m launch arcs.
            midpoints = regular_speeds[
                (regular_speeds > 0) & (regular_speeds <= 5)
            ] / sqrt(2)
            midpoints = np.round(midpoints, 9)
            self.speeds = np.union1d(regular_speeds, midpoints)
        else:
            midpoints = np.empty(0)
            self.speeds = regular_speeds
        # By station, the speeds the plan may pass at.
        if corridor is None:
            self.allowed = np.ones((len(self.stations), len(self.speeds)), dtype=bool)
        else:
            allowed = corridor.allows(self.stations, self.speeds)
            used = allowed.any(axis=0)
            self.speeds, self.allowed = self.speeds[used], allowed[:, used]
        self.half_launch_speeds = np.isin(self.speeds, midpoints)
        self.regular_speeds = np.isin(self.speeds, regular_speeds)
        self.speed_count = len(self.speeds)
        self.corridor = corridor
        self.gear_count = len(self.ratios)
        self.physical_nodes = 2 * self.gear_count * self.speed_count
        self.launch_nodes = self.physical_nodes + self.gear_count * self.speed_count
        self.layer_size = self.launch_nodes + len(self.launch_rpms) * self.speed_count
        start_speed_index = int(
            np.argmin(abs(self.speeds - self.settings.start_speed_mps))
        )
        self.source = self._node(self.initial_gear, start_speed_index)
        self.sink = len(self.stations) * self.layer_size
        self.wheel_torque_ratios = (
            np.array(self.ratios) / self.vehicle.chassis.wheel_radius_m
        )
        # Internal safety bound that keeps the graph finite. Without a time
        # weight (Economy, no target) the cheapest plan would otherwise crawl.
        # The time stopped at events comes on top: no riding can shorten it.
        self.time_limit_s = (
            min(28800, 90 + self.route.length / 2)
            + sum(
                _fixed_wait(event, settings)
                for event in self.route.events
                if event.always_stops
            )
            + sum(
                max(
                    _signal_wait(event, settings),
                    event.cycle_s or settings.traffic_light_cycle_s,
                )
                for event in signals
            )
        )
        self.edge_time_limit_s = float("inf") if signals else self.time_limit_s
        self.segments = []
        events_at = {event.distance_m: event for event in self.route.events}
        known_stops = sorted(
            event.distance_m for event in self.route.events if event.always_stops
        )
        if self.settings.finish == "stop":
            known_stops.append(self.route.length)
        # The fixed stops, by the station where the vehicle waits.
        self.waits: dict[int, Wait] = {}
        self.wet_road = []
        for index, (left, right) in enumerate(zip(self.stations, self.stations[1:])):
            road = self.interval_road(left, right)
            band = road.band if self.targets else None
            midpoint = (left + right) / 2
            age = self.route.rain_age_at(midpoint)
            wetness = (
                0.0 if age is None else max(0.0, 1 - age / settings.drying_time_hours)
            )
            wet = wetness > 0
            grip_scale = 1 - (1 - settings.wet_grip_multiplier) * wetness
            self.wet_road.append(wet)
            next_stop = bisect_right(known_stops, midpoint)
            if band and next_stop < len(known_stops):
                remaining = known_stops[next_stop] - midpoint
                deceleration = self.brake_threshold * vehicle.chassis.brake_limit_mps2
                approach_speed = sqrt(STOP_SPEED**2 + 2 * deceleration * remaining)
                minimum, target, maximum = band
                band = (
                    min(minimum, approach_speed),
                    None if target is None else min(target, approach_speed),
                    maximum,
                )
            arrival, departure = events_at.get(right), events_at.get(left)
            stops = arrival is not None and arrival.always_stops
            loads = road_loads(road, self.vehicle, 0, self.mass)
            wait = None
            if departure is not None and departure.always_stops:
                wait = self._stop_fuel(_fixed_wait(departure, settings), loads.density)
                self.waits[index] = wait
            self.segments.append(
                (
                    right - left,
                    loads,
                    road.headwind_mps,
                    band,
                    index + 2 == len(self.stations),
                    stops,
                    wait,
                    road.curvature_per_m,
                    grip_scale,
                )
            )
        chassis = self.vehicle.chassis
        self.road = {
            "length": np.array([seg[0] for seg in self.segments]),
            "headwind": np.array([seg[2] for seg in self.segments]),
            "density": np.array([seg[1].density for seg in self.segments]),
            "resist": np.array(
                [seg[1].grade_n + seg[1].rolling_n for seg in self.segments]
            ),
            "grade": np.array([seg[1].grade_n for seg in self.segments]),
            "drag": np.array(
                [0.5 * seg[1].density * chassis.drag_area_m2 for seg in self.segments]
            ),
            "brake_capacity": np.array(
                [
                    min(
                        chassis.grip_coefficient * seg[1].normal_n * seg[8],
                        chassis.brake_limit_mps2 * self.mass,
                    )
                    for seg in self.segments
                ]
            ),
            "ends": np.array([seg[4] or seg[5] for seg in self.segments]),
            "stops": np.array([seg[5] for seg in self.segments]),
            "banded": np.array([seg[3] is not None for seg in self.segments]),
            "normal": np.array([seg[1].normal_n for seg in self.segments]),
            "curvature": np.array([seg[7] for seg in self.segments]),
            "grip_scale": np.array([seg[8] for seg in self.segments]),
            "grip": np.array(
                [
                    chassis.grip_coefficient * seg[1].normal_n * seg[8]
                    for seg in self.segments
                ]
            ),
        }
        # A missing average is NaN in the arrays; tracking_cost skips it.
        for position, key in enumerate(("lower", "target", "upper")):
            self.road[key] = np.array(
                [
                    np.nan
                    if seg[3] and seg[3][position] is None
                    else seg[3][position]
                    if seg[3]
                    else 0.0
                    for seg in self.segments
                ],
                dtype=float,
            )
        self.road["idle_flow"] = self.engine.idle_fuel(self.road["density"])
        wave_heads = {}
        for event in route.events:
            if event.wave:
                head = wave_heads.get(event.wave)
                if head is None or event.distance_m < head.distance_m:
                    wave_heads[event.wave] = event
        wave_speeds = {wave.name: wave.speed_mps for wave in route.waves}
        previous_member = {}
        timed = []
        for event, station, reveal in zip(
            signals, signal_stations, reveal_distances, strict=True
        ):
            timing = wave_heads.get(event.wave, event)
            light = Signal(
                bisect_left(self.stations, reveal),
                station,
                signal_probability(timing, settings),
                _signal_wait(timing, settings),
            )
            limit = self.route.authored_band_at(np.nextafter(timing.distance_m, 0.0))[2]
            follows = None
            lag_s = 0.0
            if event.wave:
                previous = previous_member.get(event.wave)
                if previous is not None:
                    follows = previous[0]
                    lag_s = (self.stations[station] - previous[1]) / wave_speeds[
                        event.wave
                    ]
                previous_member[event.wave] = (len(timed), self.stations[station])
            timed.append(
                TimedSignal(
                    light,
                    Cycle(
                        light_phases(timing, settings, limit),
                        settings.signal_bucket_s,
                        timing.countdown,
                    ),
                    float(self.road["idle_flow"][station]),
                    float(self.road["idle_flow"][station])
                    * vehicle.start_stop.restart_fuel_idle_s,
                    vehicle.start_stop.minimum_stop_s
                    if vehicle.start_stop.enabled
                    else float("inf"),
                    self.time_weight / self.time_scale,
                    self.fuel_weight / self.fuel_scale,
                    follows=follows,
                    lag_s=lag_s,
                )
            )
        self.wave_summaries = [
            (
                wave.name,
                sum(1 for event in signals if event.wave == wave.name),
                wave.speed_mps,
            )
            for wave in route.waves
        ]
        self.timed_signals = (
            choose_cycles(timed, settings.signal_state_limit) if timed else ()
        )
        # A light is first seen at a station, never in the middle of a glide.
        self.signal_reveals = {light.base.reveal for light in self.timed_signals}
        # Mode 0 is declutched; its placeholder ratio keeps arithmetic finite.
        self.mode_ratio = np.r_[1.0, self.wheel_torque_ratios]
        self.mode_factor = np.r_[0.0, self.rpm_factors]

    def time_penalty(self) -> tuple[np.ndarray, np.ndarray] | None:
        """Slopes and offsets of lines under the squared lateness cost."""
        if self.goal is None:
            return None
        ratios = np.r_[
            0, np.geomspace(0.01, max(0.011, self.time_limit_s / self.goal), 36)
        ]
        slopes = 10 * ratios / self.goal
        return slopes, -5 * ratios**2 - slopes * self.goal

    def _stop_fuel(self, seconds: float, density: float) -> Wait:
        start_stop = self.vehicle.start_stop
        off = start_stop.enabled and seconds >= start_stop.minimum_stop_s
        burning = start_stop.restart_fuel_idle_s if off else seconds
        return Wait(seconds, float(self.engine.idle_fuel(density)) * burning, off)

    def brake_cost(
        self, force: Numeric, capacity: Numeric, duration: Numeric
    ) -> Numeric:
        excess = np.maximum(0.0, force / capacity - self.brake_threshold)
        return BRAKE_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def rev_cost(self, rpm0: Numeric, rpm1: Numeric, duration: Numeric) -> Numeric:
        """Penalty for revving near the redline, averaged over both ends."""
        redline = self.vehicle.engine.redline_rpm
        start = self.settings.high_rpm_threshold * redline
        span = max(redline - start, 1.0)
        excess0 = np.maximum(0.0, (rpm0 - start) / span)
        excess1 = np.maximum(0.0, (rpm1 - start) / span)
        return (
            REV_PENALTY_WEIGHT
            * (excess0**2 + excess1**2)
            / 2
            * duration
            / self.time_scale
        )

    def lug_cost(self, rpm: Numeric, load: Numeric, duration: Numeric) -> Numeric:
        """Penalty for wide throttle at low RPM, fading out above idle."""
        idle = self.vehicle.engine.idle_rpm
        ceiling = self.lug_ceiling
        if ceiling <= idle:
            return np.zeros(np.broadcast(rpm, load, duration).shape)
        closeness = np.clip((ceiling - rpm) / (ceiling - idle), 0.0, 1.0)
        threshold = self.settings.lug_load_threshold
        excess = np.maximum(0.0, load - threshold) / max(1 - threshold, 1e-9)
        return (
            LUG_PENALTY_WEIGHT * (closeness * excess) ** 2 * duration / self.time_scale
        )

    def tip_in(
        self, rpm: Numeric, load: Numeric, flow: Numeric, engaged: Numeric
    ) -> tuple[Numeric, Numeric]:
        """Hesitation cost and extra fuel of opening a closed throttle.

        The delay is a fixed lag plus a number of power cycles (one per two
        revolutions), scaled by the throttle opening. Torque is taken to ramp
        linearly over the delay, so half of it is lost as travel time.
        """
        system = self.vehicle.engine.fuel_system
        cycles_per_s = np.maximum(rpm, 1.0) / 120
        delay = (system.tip_in_lag_s + system.tip_in_cycles / cycles_per_s) * load
        extra = system.tip_in_enrichment * flow * np.minimum(delay, engaged)
        cost = (
            TIP_IN_WEIGHT * 0.5 * delay / self.time_scale
            + self.fuel_weight * extra / self.fuel_scale
        )
        return cost, extra

    def corner_load(
        self, v0: Numeric, v1: Numeric, curvature: Numeric, grip: Numeric
    ) -> tuple[Numeric, Numeric]:
        lateral_acceleration = np.maximum(v0, v1) ** 2 * curvature
        return lateral_acceleration, self.mass * lateral_acceleration / grip

    def _corner_cost(self, grip_fraction: Numeric, duration: Numeric) -> Numeric:
        excess = np.maximum(0.0, grip_fraction - self.corner_threshold)
        return CORNER_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def _corner_force_limit(
        self, grip_fraction: Numeric, curvature: Numeric, grip: Numeric
    ) -> Numeric:
        remaining = CORNER_GRIP_LIMIT**2 - grip_fraction**2
        capacity = np.where(
            remaining >= 0, grip * np.sqrt(np.maximum(0, remaining)), -1
        )
        return np.where(curvature > 0, capacity, np.inf)

    def tracking_cost(
        self, v0: Numeric, v1: Numeric, duration: Numeric, band: tuple | None
    ) -> Numeric:
        """Speed-band penalty integrated over a linear speed change."""
        if not band:
            return np.zeros(np.broadcast(v0, v1).shape)
        lower, target, upper = band
        # A missing average (None or NaN) adds no tracking penalty. Its slow
        # and fast edges sit on the band limits, which zeroes that term.
        target = np.asarray(np.nan if target is None else target, dtype=float)
        has_target = np.isfinite(target)
        target = np.where(has_target, target, 0.0)
        # A missing maximum contributes no upper penalty. Substitute the edge's
        # highest speed to keep the penalty arithmetic finite.
        if not np.all(np.isfinite(upper)):
            upper = np.where(
                np.isfinite(upper), upper, np.maximum(target, np.maximum(v0, v1))
            )
        below, below_sq = _positive_moments(lower - v0, lower - v1)
        above, above_sq = _positive_moments(v0 - upper, v1 - upper)
        tolerance = target * self.settings.reference_deadband
        slow = np.where(has_target, target - tolerance, lower)
        fast = np.where(has_target, target + tolerance, upper)
        _, slow_sq = _positive_moments(slow - v0, slow - v1)
        _, fast_sq = _positive_moments(v0 - fast, v1 - fast)
        # Cap the reference deviation at the speed-band limits. Beyond them
        # only the separate minimum/maximum penalties keep increasing.
        reference_sq = np.where(
            slow > lower, slow_sq - below_sq - 2 * (slow - lower) * below, 0
        )
        reference_sq += np.where(
            fast < upper, fast_sq - above_sq - 2 * (upper - fast) * above, 0
        )
        return (
            duration
            / 100
            * (
                self.settings.below_weight * below_sq
                + self.settings.above_weight * above_sq
                + self.settings.reference_weight * np.maximum(0, reference_sq)
            )
        )

    def _road_arrays(self, index: int | np.ndarray) -> dict[str, Any]:
        """Per-interval road terms for interval indices, broadcast-ready."""
        index = np.asarray(index)
        return {key: values[index] for key, values in self.road.items()}

    def _drag(self, rpm: Numeric) -> Numeric:
        return gearbox_drag(self.vehicle.drivetrain, rpm)

    def _held(
        self,
        index: int | np.ndarray,
        v0: Numeric,
        v1: Numeric,
        mode: int | np.ndarray,
        *,
        closed: bool,
        brake_only=False,
        gap: Numeric = 0.0,
        work: Numeric = 0.0,
    ) -> Any:
        """Terms of intervals ridden declutched (mode 0) or in gear ``mode``.

        Arguments broadcast. In gear, ``closed`` holds the throttle closed;
        otherwise the engine supplies the demand. Brakes cover the
        remaining force, so a negative brake marks an infeasible pair.
        In gear, a shift keeps the clutch open for the first ``gap`` seconds and
        takes ``work`` from the wheels as it closes; an upshift gives work back.
        """
        vehicle = self.vehicle
        road = self._road_arrays(index)
        mean = (v0 + v1) / 2
        acceleration = (v1**2 - v0**2) / (2 * road["length"])
        air = mean + road["headwind"]
        force = (
            self.inertial_mass * acceleration
            + road["resist"]
            + road["drag"] * air * abs(air)
        )
        duration = road["length"] / np.maximum(mean, 1e-9)
        share = np.maximum(1 - gap / duration, 1e-9)
        sync_force = work / road["length"]
        needed = (force + sync_force) / share
        mode = np.asarray(mode)
        efficiency = vehicle.drivetrain.efficiency
        ratio = self.mode_ratio[mode]
        rpm = mean * self.mode_factor[mode]
        crank = self.crank_inertia * ratio * acceleration + self._drag(rpm)
        demand = (
            np.full(np.broadcast(force, rpm).shape, -1e9)
            if closed
            else needed / ratio * np.where(needed >= 0, 1 / efficiency, efficiency)
            + crank
        )
        operation = self.engine.operate(
            np.maximum(rpm, 1.0), demand, road["density"], shaft_only=brake_only
        )
        shaft = operation if brake_only else operation[0]
        wheel = shaft - crank
        engaged = mode > 0
        drive = np.where(
            engaged,
            wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency) * share
            - sync_force,
            0,
        )
        brake = drive - force
        if brake_only:
            return brake
        _, load, flow = operation
        coupled = np.where(engaged, share, 0.0) * duration
        fuel = flow * coupled + road["idle_flow"] * (duration - coupled)
        load = np.where(engaged, load, 0.0)
        tip_cost = 0.0
        if np.any(gap):
            # The throttle was closed for the shift.
            idle = vehicle.engine.idle_rpm
            opening = np.where(np.asarray(gap) > 0, load, 0.0)
            tip_cost, extra = self.tip_in(
                np.maximum(v0 * self.mode_factor[mode], idle), opening, flow, coupled
            )
            fuel = fuel + extra
        band = (road["lower"], road["target"], road["upper"])
        tracking = np.where(
            road["banded"], self.tracking_cost(v0, v1, duration, band), 0.0
        )
        cost = (
            tracking + self.time_weight * duration
        ) / self.time_scale + self.fuel_weight * fuel / self.fuel_scale
        cost += self.brake_cost(brake, road["brake_capacity"], duration) + tip_cost
        factor = self.mode_factor[mode]
        cost += self.rev_cost(v0 * factor, v1 * factor, duration)
        cost += np.where(engaged, self.lug_cost(rpm, load, coupled), 0.0)
        if np.any(road["curvature"]):
            _, fraction = self.corner_load(v0, v1, road["curvature"], road["grip"])
            cost += self._corner_cost(fraction, duration)
        return duration, fuel, load, brake, drive, cost

    def _glide_drive_allowed(
        self,
        index: int | np.ndarray,
        v0: Numeric,
        v1: Numeric,
        mode: int | np.ndarray,
        drive: np.ndarray,
        brake: np.ndarray,
    ) -> np.ndarray:
        road = self._road_arrays(index)
        traction, front = drive_limits(
            self.vehicle.chassis,
            road["normal"],
            road["grade"],
            self.mass,
            (v1**2 - v0**2) / (2 * road["length"]),
        )
        efficiency = self.vehicle.drivetrain.efficiency
        torque = (
            drive
            * np.where(drive >= 0, 1 / efficiency, efficiency)
            / self.mode_ratio[mode]
        )
        allowed = (
            (drive <= 0) | ((drive <= traction * road["grip_scale"]) & (front >= 0))
        ) & (abs(torque) <= self.clutch_torque_limit)
        if np.any(road["curvature"]):
            _, fraction = self.corner_load(v0, v1, road["curvature"], road["grip"])
            capacity = self._corner_force_limit(
                fraction, road["curvature"], road["grip"]
            )
            allowed &= abs(drive - brake) <= capacity
        return allowed

    def _natural(
        self, index: int | np.ndarray, v0: Numeric, mode: int | np.ndarray
    ) -> np.ndarray:
        """End speed of unbraked declutched or closed-throttle intervals.

        Declutched, the mean-speed force balance is a quadratic in the end
        speed. In gear, Newton steps start from that solution. The result is
        nudged down so any residual becomes a small brake force, keeping the
        interval physically valid and its energy balance exact.
        """
        road = self._road_arrays(index)
        inertia = self.inertial_mass / (2 * road["length"])
        drag = road["drag"]
        offset = v0 / 2 + road["headwind"]
        shape = np.broadcast(v0, offset, mode).shape
        result = np.full(shape, np.nan)
        for sign in (1, -1):
            a = inertia + sign * drag / 4
            b = sign * drag * offset
            c = sign * drag * offset**2 + road["resist"] - inertia * v0**2
            disc = b**2 - 4 * a * c
            root = (-b + np.sqrt(np.maximum(disc, 0))) / (2 * a)
            ok = (disc >= 0) & (root >= 0) & (sign * (root / 2 + offset) >= 0)
            result = np.where(np.isnan(result) & ok, root, result)
        engaged = np.broadcast_to(np.asarray(mode) > 0, shape)
        if engaged.any():
            speed = np.nan_to_num(result, nan=0.0)
            step = 1e-4
            for _ in range(4):
                brake = self._held(index, v0, speed, mode, closed=True, brake_only=True)
                ahead = self._held(
                    index, v0, speed + step, mode, closed=True, brake_only=True
                )
                slope = (ahead - brake) / step
                change = np.divide(
                    brake, slope, out=np.zeros_like(brake), where=slope < 0
                )
                speed = np.maximum(0.0, speed - np.where(engaged, change, 0))
            brake = self._held(index, v0, speed, mode, closed=True, brake_only=True)
            converged = abs(brake) <= 1e-6 * self.inertial_mass * G
            result = np.where(engaged, np.where(converged, speed, np.nan), result)
        return np.where(result > 1e-6, result - 1e-7, np.nan)

    def _pull(
        self,
        index: np.ndarray,
        v0: np.ndarray,
        gear: np.ndarray,
        gap: Numeric = 0.0,
        work: Numeric = 0.0,
    ) -> np.ndarray:
        """End speed of intervals ridden at full throttle in one gear.

        Newton steps on the force balance at the mean speed. As in
        ``_natural``, the result is nudged down to keep the interval valid.
        ``gap`` and ``work`` are those of ``_held``.
        """
        road = self._road_arrays(index)
        ratio, factor = self.mode_ratio[gear], self.mode_factor[gear]
        lever = ratio * self.vehicle.drivetrain.efficiency
        length = road["length"]
        crank = self.crank_inertia * ratio
        redline = self.vehicle.engine.redline_rpm
        # Only an open clutch lets the vehicle slow down here.
        slowest = np.where(np.asarray(gap) > 0, v0 / 2, v0)

        def surplus(v1: np.ndarray) -> np.ndarray:
            mean = (v0 + v1) / 2
            acceleration = (v1**2 - v0**2) / (2 * length)
            rpm, air = mean * factor, mean + road["headwind"]
            torque = self.engine.torque(1.0, rpm, road["density"])
            torque = torque * np.clip((redline - rpm) / 150, 0, 1) - self._drag(rpm)
            share = np.maximum(0, 1 - gap * mean / length)
            return (
                (torque - crank * acceleration) * lever * share
                - work / length
                - self.inertial_mass * acceleration
                - road["resist"]
                - road["drag"] * air * abs(air)
            )

        inertia = (self.inertial_mass + crank * lever) / (2 * length)
        speed = np.sqrt(v0**2 + np.maximum(0, surplus(v0)) / inertia)
        step = 1e-4
        for _ in range(4):
            force = surplus(speed)
            slope = (surplus(speed + step) - force) / step
            change = np.divide(force, slope, out=np.zeros_like(force), where=slope < 0)
            speed = np.maximum(slowest, speed - change)
        converged = abs(surplus(speed)) <= 1e-6 * self.inertial_mass * G
        return np.where(converged, speed - 1e-7, np.nan)

    def all_glides(
        self, first=0, last: int | None = None, progress: ProgressCallback | None = None
    ) -> Edges | None:
        """Edges that cross 2 to ``GLIDE_SEGMENTS`` intervals.

        The throttle is held closed (glides, declutched or in gear) or fully
        open (pulls), or a gear shift outlasts its first interval. Speed follows
        the exact motion and is rounded to the grid only in the final interval.
        Edges starting at stations ``first`` to ``last`` (exclusive, default the
        end) are evaluated together.
        """
        last = len(self.segments) if last is None else last
        stage = StageProgress(progress, "glides", 3 * GLIDE_SEGMENTS)
        blocks = [
            *self._held_edges(first, last, False, stage, 0),
            *self._held_edges(first, last, True, stage, GLIDE_SEGMENTS),
            *self._shift_edges(first, last, stage, 2 * GLIDE_SEGMENTS),
        ]
        stage.finish()
        if not blocks:
            return None
        glides = _join_edges(blocks)
        order = np.argsort(glides.tails // self.layer_size, kind="stable")
        return glides.take(order)

    def _held_edges(
        self, first: int, last: int, pull: bool, stage: StageProgress, done: int
    ) -> list[Edges]:
        """Glides or, with ``pull``, full-throttle runs. See ``all_glides``."""
        engine = self.vehicle.engine
        count, size = len(self.segments), self.layer_size
        lowest_rpm = engine.idle_rpm * (1.15 if pull else 1)

        def rpm_ok(speed: np.ndarray, mode: np.ndarray) -> np.ndarray:
            rpm = speed * self.mode_factor[mode]
            return (mode == 0) | ((rpm >= lowest_rpm) & (rpm <= engine.redline_rpm))

        grid = self.speeds[None, :]
        gears = np.arange(self.gear_count + 1)[:, None]
        initial_mode, initial_column = np.nonzero(
            (grid >= 1) & rpm_ok(grid, gears) & ((gears > 0) | (not pull))
        )
        offset, chosen = np.nonzero(self.allowed[first:last, initial_column])
        start = first + offset
        mode, column = initial_mode[chosen], initial_column[chosen]
        speed = self.speeds[column]
        totals = np.zeros((3, len(start)))  # time, fuel, cost
        possible_stop = np.zeros(count + 1, dtype=bool)
        possible_stop[list(self.signal_stations)] = True
        control_boundary = possible_stop.copy()
        control_boundary[list(self.signal_reveals)] = True
        blocks = []
        for k in range(min(GLIDE_SEGMENTS, count)):
            if not len(start):
                break
            stage.advance(done + k)
            index = start + k
            natural = (self._pull if pull else self._natural)(index, speed, mode)
            if k:
                below = np.searchsorted(self.speeds, np.nan_to_num(natural) + 1e-9) - 1
                road = self._road_arrays(index)
                landings = (below,) if pull else (below, below + 1)
                for raised, target in enumerate(landings):
                    target = np.clip(target, 0, self.speed_count - 1)
                    landing = self.speeds[target]
                    duration, fuel, _, brake, drive, cost = self._held(
                        index, speed, landing, mode, closed=False
                    )
                    finish = np.where(
                        road["stops"],
                        landing == STOP_SPEED,
                        np.where(
                            road["ends"],
                            (landing == STOP_SPEED)
                            if self.settings.finish == "stop"
                            else landing >= self.finish_min - 1e-8,
                            (landing >= 1)
                            | (possible_stop[index + 1] & (landing == STOP_SPEED)),
                        ),
                    )
                    valid = (
                        np.isfinite(natural)
                        & finish
                        & self.allowed[index + 1, target]
                        & rpm_ok(landing, mode)
                        & (brake >= -1e-7)
                        & (brake <= road["brake_capacity"] + 1e-9)
                        & (totals[0] + duration <= self.edge_time_limit_s)
                        & self._glide_drive_allowed(
                            index, speed, landing, mode, drive, brake
                        )
                    )
                    if pull:
                        # A pull that gains nothing is a cruise.
                        valid &= below > column
                    if raised:
                        # Only an engine can lift the end speed.
                        valid &= (mode > 0) & (below + 1 < self.speed_count)
                    for gear in range(1, self.gear_count + 1):
                        for source, head_mode in ((0, -gear), (gear, gear)):
                            chosen = valid & (mode == source)
                            if not chosen.any():
                                continue
                            local = (
                                self._coast_node(gear, column[chosen])
                                if source == 0
                                else self._node(gear, column[chosen])
                            )
                            zeros = np.zeros(int(chosen.sum()))
                            blocks.append(
                                Edges(
                                    local + start[chosen] * size,
                                    self._node(head_mode, target[chosen])
                                    + (index[chosen] + 1) * size,
                                    (totals[2] + cost)[chosen],
                                    (totals[0] + duration)[chosen],
                                    (totals[1] + fuel)[chosen],
                                    zeros + pull,
                                    zeros,
                                    zeros,
                                    np.full(len(zeros), k + 1),
                                )
                            )
                    coast = valid & (mode == 0) & (self.road["length"][start] <= 12)
                    if coast.any():
                        blocks.extend(
                            self._spanning_shifts(
                                start[coast],
                                column[coast],
                                target[coast],
                                (totals[2] + cost)[coast],
                                (totals[0] + duration)[coast],
                                (totals[1] + fuel)[coast],
                                duration[coast],
                                brake[coast],
                                k + 1,
                            )
                        )
            alive = (
                (index + 1 < count)
                & ~self.road["ends"][index]
                & ~control_boundary[index + 1]
                & np.isfinite(natural)
                & (natural >= 1)
                & rpm_ok(natural, mode)
            )
            if not alive.any():
                break
            start, mode, column = start[alive], mode[alive], column[alive]
            index, speed, natural = index[alive], speed[alive], natural[alive]
            totals = totals[:, alive]
            duration, fuel, _, brake, drive, cost = self._held(
                index, speed, natural, mode, closed=not pull
            )
            keep = self._glide_drive_allowed(index, speed, natural, mode, drive, brake)
            start, mode, column = start[keep], mode[keep], column[keep]
            totals = (totals + np.array([duration, fuel, cost]))[:, keep]
            speed = natural[keep]
        return blocks

    def _through_shift(
        self,
        index: np.ndarray,
        speed: np.ndarray,
        gear: np.ndarray,
        gap: np.ndarray,
        work: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Carry gear shifts with ``gap`` seconds left through one interval.

        Returns whether the clutch closes in it, the end speed with full
        throttle from then on, and the end speed without closing the clutch.
        """
        coasted = self._natural(index, speed, 0)
        closes = gap * (speed + coasted) < 2 * self.road["length"][index]
        reached = coasted.copy()
        k = np.flatnonzero(closes)
        reached[k] = self._pull(index[k], speed[k], gear[k], gap[k], work[k])
        return closes, reached, coasted

    def _shift_edges(
        self, first: int, last: int, stage: StageProgress, done: int
    ) -> list[Edges]:
        """Shifts to the next gear up or down that outlast their first interval.

        The vehicle rolls until the clutch closes, then drives to any speed on
        the grid by the end of that interval or, after full throttle, the next.
        """
        engine = self.vehicle.engine
        count, size = len(self.segments), self.layer_size
        offset, column = np.nonzero(self.allowed[first:last])
        states = []
        for gear in range(1, self.gear_count + 1):
            for prior in (gear - 1, gear + 1):
                if not 1 <= prior <= self.gear_count:
                    continue
                speed = self.speeds[column]
                before, after = (speed * self.rpm_factors[g - 1] for g in (prior, gear))
                delay, work, _, _ = self.engagement(gear, speed, prior)
                k = np.flatnonzero(
                    (speed >= 1)
                    & (np.minimum(before, after) >= 1.15 * engine.idle_rpm)
                    & (np.maximum(before, after) <= engine.redline_rpm)
                    # A longer interval holds the whole shift: see _segment.
                    & (
                        self.road["length"][first + offset]
                        < speed * (delay + MIN_ENGAGED_S)
                    )
                )
                states.append(
                    (
                        first + offset[k],
                        column[k],
                        np.full(len(k), prior),
                        np.full(len(k), gear),
                        delay[k],
                        work[k],
                    )
                )
        if not states:
            return []
        start, column, prior, gear, gap, work = map(np.concatenate, zip(*states))
        speed = self.speeds[column]
        totals = np.zeros((3, len(start)))  # time, fuel, cost
        totals[2] = SHIFT_COST_S / self.time_scale
        boundary = np.zeros(count + 1, dtype=bool)
        boundary[[*self.signal_stations, *self.signal_reveals]] = True
        blocks = []
        for k in range(min(GLIDE_SEGMENTS, count)):
            if not len(start):
                break
            stage.advance(done + k)
            index = start + k
            closes, reached, coasted = self._through_shift(
                index, speed, gear, gap, work
            )
            if k:
                # Every grid speed from rolling on to full throttle.
                low = np.searchsorted(self.speeds, np.nan_to_num(coasted))
                high = np.searchsorted(self.speeds, np.nan_to_num(reached) + 1e-9)
                choices = np.where(closes, np.maximum(high - low, 0), 0)
                row = np.repeat(np.arange(len(start)), choices)
                target = np.arange(len(row)) - np.repeat(
                    np.cumsum(choices) - choices - low, choices
                )
                station, landing = index[row], self.speeds[target]
                keep = (
                    self.allowed[station + 1, target]
                    & (landing >= 1)
                    & (landing * self.mode_factor[gear[row]] <= engine.redline_rpm)
                    & ~self.road["stops"][station]
                    & (
                        ~self.road["ends"][station]
                        | (
                            (self.settings.finish != "stop")
                            & (landing >= self.finish_min - 1e-8)
                        )
                    )
                )
                row, target = row[keep], target[keep]
                station, landing = station[keep], landing[keep]
                duration, fuel, load, brake, drive, cost = self._held(
                    station,
                    speed[row],
                    landing,
                    gear[row],
                    closed=False,
                    gap=gap[row],
                    work=work[row],
                )
                share = 1 - gap[row] / duration
                pushing = (drive + work[row] / self.road["length"][station]) / share
                keep = (
                    # Brakes would only waste the power.
                    (abs(brake) <= 1e-6 * self.inertial_mass)
                    & (totals[0][row] + duration <= self.edge_time_limit_s)
                    & self._glide_drive_allowed(
                        station, speed[row], landing, gear[row], pushing, brake
                    )
                )
                row, target = row[keep], target[keep]
                zeros = np.zeros(len(row))
                blocks.append(
                    Edges(
                        self._node(prior[row], column[row]) + start[row] * size,
                        self._node(gear[row], target) + (index[row] + 1) * size,
                        totals[2][row] + cost[keep],
                        totals[0][row] + duration[keep],
                        totals[1][row] + fuel[keep],
                        load[keep],
                        zeros,
                        zeros,
                        zeros + k + 1,
                    )
                )
            alive = np.flatnonzero(
                (index + 1 < count)
                & ~self.road["ends"][index]
                & ~boundary[index + 1]
                & (reached >= 1)
                & (gap > 0)
            )
            if not len(alive):
                break
            start, column, prior, gear, gap, work, index, speed, reached, closes = (
                values[alive]
                for values in (
                    start,
                    column,
                    prior,
                    gear,
                    gap,
                    work,
                    index,
                    speed,
                    reached,
                    closes,
                )
            )
            duration, fuel, _, brake, drive, cost = self._held(
                index,
                speed,
                reached,
                np.where(closes, gear, 0),
                closed=False,
                gap=np.where(closes, gap, 0),
                work=np.where(closes, work, 0),
            )
            totals = totals[:, alive] + np.array([duration, fuel, cost])
            share = np.where(closes, 1 - gap / duration, 1)
            pushing = (
                drive + np.where(closes, work, 0) / self.road["length"][index]
            ) / np.maximum(share, 1e-9)
            keep = self._glide_drive_allowed(
                index, speed, reached, np.where(closes, gear, 0), pushing, brake
            )
            gap = np.where(closes, 0, gap - duration)
            work = np.where(closes, 0, work)
            start, column, prior, gear, gap, work, speed = (
                values[keep]
                for values in (start, column, prior, gear, gap, work, reached)
            )
            totals = totals[:, keep]
        return blocks

    def _spanning_shifts(
        self,
        start: np.ndarray,
        column: np.ndarray,
        landing: np.ndarray,
        cost: np.ndarray,
        elapsed: np.ndarray,
        fuel: np.ndarray,
        last_time: np.ndarray,
        brake: np.ndarray,
        span: int,
    ) -> Iterator[Edges]:
        """Finish an open-clutch synchronization after several short intervals."""
        vehicle = self.vehicle
        end_speed = self.speeds[landing]
        first_length = self.road["length"][start]
        first_time = first_length / np.maximum(self.speeds[column], 0.1)
        last_length = self.road["length"][start + span - 1]
        for gear in range(1, self.gear_count + 1):
            delay, work, _, _ = self.engagement(gear, end_speed, None)
            rpm = end_speed * self.rpm_factors[gear - 1]
            valid = (rpm >= vehicle.engine.idle_rpm * 1.15) & (
                rpm <= vehicle.engine.redline_rpm
            )
            # The wheel supplies the synchronization work in the final interval.
            # Keep only landings with enough natural deceleration to pay for it.
            valid &= brake * last_length >= work - 1e-9
            valid &= (first_length <= 12) & (
                self.speeds[column] * self.rpm_factors[gear - 1]
                >= vehicle.engine.idle_rpm
            )
            for prior in range(max(1, gear - 1), min(self.gear_count, gear + 1) + 1):
                changing = prior != gear
                deadline = delay + int(changing) * vehicle.drivetrain.click_time_s
                keep = (
                    valid
                    & (first_time < deadline)
                    & (elapsed >= deadline)
                    & (elapsed - last_time < deadline)
                )
                zeros = np.zeros(int(keep.sum()))
                if not len(zeros):
                    continue
                score = (
                    cost[keep]
                    + int(changing) * SHIFT_COST_S / self.time_scale
                    + self.clutch_penalty / self.fuel_scale
                )
                yield Edges(
                    self._coast_node(prior, column[keep])
                    + start[keep] * self.layer_size,
                    self._node(gear, landing[keep])
                    + (start[keep] + span) * self.layer_size,
                    score,
                    elapsed[keep],
                    fuel[keep],
                    zeros,
                    zeros,
                    zeros,
                    np.full(len(zeros), -span),
                )

    def expand_shift(
        self,
        start: int,
        span: int,
        v0: float,
        v1: float,
        source_mode: int,
        gear: int,
    ) -> Iterator[PlanRow]:
        """Rows of an edge from ``_spanning_shifts``."""
        rows = self.expand_glide(start, span, v0, v1, -gear, -gear)
        _, work, heat, sync = map(float, self.engagement(gear, v1, None))
        selected = self.selected_gear(source_mode)
        click = self.vehicle.drivetrain.click_time_s if selected != gear else None
        duration = sum(row.time_s for row in rows)
        elapsed = 0.0
        for offset, row in enumerate(rows):
            final = offset == span - 1
            seconds, brake, drive = row.time_s, row.brake_n, row.drive_n
            clicking = click is not None and elapsed < click <= elapsed + seconds
            next_gear = gear if clicking else selected
            # Store the validated model force and split the synchronization time
            # across the phases traversed by the graph edge.
            if final:
                drive = -work / self.road["length"][row.index]
                brake = max(0, brake + drive)
            sync_duration = max(
                0, min(elapsed + seconds, duration) - max(elapsed, duration - sync)
            )
            phase = ShiftPhase(
                click - elapsed if clicking else None,
                sync_duration,
                heat if final else 0,
                seconds if final else None,
            )
            yield replace(
                row,
                previous_gear=source_mode if offset == 0 else -selected,
                gear=gear if final else -next_gear,
                brake_n=brake,
                drive_n=drive,
                phase=phase,
            )
            elapsed += seconds
            selected = next_gear

    def expand_gear_shift(
        self, start: int, span: int, v0: float, v1: float, prior: int, gear: int
    ) -> Iterator[PlanRow]:
        """Rows of an edge from ``_shift_edges``, recomputed as in the build."""
        delay, work, heat, sync = map(float, self.engagement(gear, v0, prior))
        click = self.vehicle.drivetrain.shift_time_s
        speed, gap, elapsed = np.array([v0]), np.array([delay]), 0.0
        selected, previous = prior, prior
        for k in range(span):
            index = np.array([start + k])
            closes, reached, _ = self._through_shift(
                index, speed, np.array([gear]), gap, np.array([work])
            )
            end = np.array([v1]) if k == span - 1 else reached
            closed = bool(closes[0])
            duration, fuel, load, brake, drive, _ = self._held(
                index,
                speed,
                end,
                np.array([gear if closed else 0]),
                closed=False,
                gap=gap if closed else 0.0,
                work=work if closed else 0.0,
            )
            seconds, left = float(duration[0]), float(gap[0])
            phase = None
            if left > 0:
                open_s = min(left, seconds)
                clicking = elapsed < click <= elapsed + open_s
                if clicking:
                    selected = gear
                landing_rpm = float(speed[0]) * self.rpm_factors[gear - 1]
                free_rpm = v0 * self.rpm_factors[prior - 1]
                phase = ShiftPhase(
                    click - elapsed if clicking else None,
                    max(0.0, open_s - max(0.0, left - sync)),
                    heat if closed else 0.0,
                    left if closed else None,
                    tuple(
                        free_rpm + (landing_rpm - free_rpm) * moment / delay
                        for moment in (elapsed, elapsed + open_s)
                    ),
                )
            mode = gear if closed else -selected
            yield PlanRow(
                start + k,
                float(speed[0]),
                float(end[0]),
                previous,
                mode,
                seconds,
                float(fuel[0]),
                float(load[0]),
                max(0.0, float(brake[0])),
                float(drive[0]),
                phase,
            )
            previous, elapsed = mode, elapsed + seconds
            gap = np.zeros(1) if closed else gap - duration
            work = 0.0 if closed else work
            speed = end

    def expand_glide(
        self,
        start: int,
        span: int,
        v0: float,
        v1: float,
        previous_gear: int,
        gear: int,
        pull=False,
    ) -> list[PlanRow]:
        """Per-interval rows of a held-throttle edge, recomputed as in the build."""
        rows, speed = [], np.array([v0])
        mode = max(0, gear)
        move = self._pull if pull else self._natural
        for k in range(span):
            index, final = start + k, k == span - 1
            end = np.array([v1]) if final else move(index, speed, mode)
            duration, fuel, load, brake, drive, _ = self._held(
                index, speed, end, mode, closed=not (final or pull)
            )
            rows.append(
                PlanRow(
                    index,
                    float(speed[0]),
                    float(end[0]),
                    previous_gear if k == 0 else gear,
                    gear,
                    float(duration[0]),
                    float(fuel[0]),
                    float(load[0]),
                    max(0.0, float(brake[0])),
                    float(drive[0]),
                )
            )
            speed = end
        return rows

    def _node(self, mode: int | np.ndarray, speed_index: int | np.ndarray) -> Any:
        """A positive gear is coupled and a negative gear is declutched."""
        state = np.abs(mode) - 1 + (mode < 0) * self.gear_count
        return state * self.speed_count + speed_index

    def _coast_node(self, gear: int, speed_index: int | np.ndarray) -> Any:
        """Both clutch states can enter the same unpowered transition."""
        return self.physical_nodes + self._node(gear, speed_index)

    def _launch_node(
        self, option: int | np.ndarray, speed_index: int | np.ndarray
    ) -> Any:
        return self.launch_nodes + option * self.speed_count + speed_index

    def launch_option(self, mode: int) -> int | None:
        return mode - self.gear_count - 1 if mode > self.gear_count else None

    def selected_gear(self, mode: int) -> int:
        return 1 if mode > self.gear_count else abs(mode)

    def decode(self, node: int) -> tuple[float, int]:
        """Return speed and the signed gear mode."""
        state, speed_index = divmod(int(node) % self.layer_size, self.speed_count)
        if state >= 3 * self.gear_count:
            gear = state - 2 * self.gear_count + 1
        else:
            gear = (
                state + 1 if state < self.gear_count else -(state - self.gear_count + 1)
            )
        return float(self.speeds[speed_index]), gear

    def engagement(
        self, gear: int, v0: Numeric, prior: int | None
    ) -> tuple[Numeric, Numeric, Numeric, Numeric]:
        """Clutch delay, work drawn from the wheels and slip heat at engagement.

        ``prior`` is ``None`` from the declutched state or the previous gear for
        a shift. The clutch brings the crank from its free speed to the gearbox
        speed: the wheels supply J·ω·(ω − ω₀), of which ½J·(ω − ω₀)² is slip
        heat and the remainder the crank's kinetic energy.
        """
        engine = self.vehicle.engine
        idle = engine.idle_rpm * RPM_TO_RAD_S
        target = v0 * self.rpm_factors[gear - 1] * RPM_TO_RAD_S
        shifting = prior is not None
        if shifting:
            start = np.maximum(v0 * self.rpm_factors[prior - 1], engine.idle_rpm)
            losses = (
                self.engine.fmep(start) + self.engine.pumping
            ) * self.engine.mep_to_torque
            start = np.maximum(
                idle,
                start * RPM_TO_RAD_S
                - losses * self.vehicle.drivetrain.shift_time_s / self.crank_inertia,
            )
        else:
            start = idle
        # Below idle, the first-gear launch slips at launch RPM instead.
        start = np.where(target > idle, start, target)
        difference = target - start
        sync_time = self.vehicle.drivetrain.clutch_engage_s + np.minimum(
            0.45, self.crank_inertia * abs(difference) / self.clutch_torque_limit
        )
        delay = sync_time + (self.vehicle.drivetrain.shift_time_s if shifting else 0)
        work = self.crank_inertia * target * difference
        heat = 0.5 * self.crank_inertia * difference**2
        return delay, work, heat, sync_time

    def spin_up(self, rpm: float, density: float) -> tuple[float, float]:
        idle = self.vehicle.engine.idle_rpm
        midpoint = (idle + rpm) / 2
        torque = float(self.engine.torque(1.0, midpoint, density))
        time = self.crank_inertia * (rpm - idle) * RPM_TO_RAD_S / max(torque, 1e-9)
        return time, time * float(self.engine.operate(midpoint, torque, density)[2])

    def _launch_edges(
        self,
        v0: np.ndarray,
        v1: np.ndarray,
        rows: np.ndarray,
        cols: np.ndarray,
        acceleration: np.ndarray,
        force: np.ndarray,
        duration: np.ndarray,
        allowed: np.ndarray,
        traction: np.ndarray,
        front: np.ndarray,
        density: float,
        band: Band | None,
        starting: bool,
    ) -> Iterator[Edges]:
        """Hold the selected launch RPM until wheel and crank speeds match."""
        ratio = self.wheel_torque_ratios[0]
        factor = self.rpm_factors[0]
        efficiency = self.vehicle.drivetrain.efficiency
        engine = self.vehicle.engine
        demand = force / (ratio * efficiency)
        # The gearbox still turns slowly here: its drag takes the low-speed value.
        demand = demand + self._drag(0.0)
        locked_demand = demand + self.crank_inertia * ratio * acceleration
        # Uphill launches may need to hold a moving speed through a short
        # interval before the next discrete speed becomes reachable.
        moving = (v1 >= v0) & (force >= 0)
        base = (
            allowed
            & moving
            & (front >= 0)
            & (force <= traction)
            & (demand <= self.clutch_torque_limit)
        )
        if self.settings.launch_max_accel_mps2 is not None:
            base &= acceleration <= self.settings.launch_max_accel_mps2
        if not base.any():
            return
        for option, rpm in enumerate(self.launch_rpms):
            lock = rpm / factor
            valid = base & (v0 < lock) & (v1 * factor <= engine.redline_rpm)
            if self.settings.launch_release_time_s is not None:
                max_accel = (
                    lock - self.settings.start_speed_mps
                ) / self.settings.launch_release_time_s
                valid &= acceleration <= max_accel
            valid &= demand <= self.engine.torque(1.0, rpm, density)
            locked_rpm = np.maximum(rpm, (lock + v1) * factor / 2)
            valid &= (v1 <= lock) | (
                locked_demand <= self.engine.torque(1.0, locked_rpm, density)
            )
            k = np.flatnonzero(valid)
            if not len(k):
                continue
            start, end = v0[k], v1[k]
            travel = duration[k]
            slip = travel * np.divide(
                lock - start,
                end - start,
                out=np.ones_like(travel),
                where=end > lock,
            )
            _, load, flow = self.engine.operate(rpm, demand[k], density)
            _, _, locked_flow = self.engine.operate(
                locked_rpm[k], locked_demand[k], density
            )
            elapsed, fuel = travel.copy(), flow * slip + locked_flow * (travel - slip)
            # The throttle opens once, as the launch leaves rest.
            opening = np.where(starting | (start <= STOP_SPEED + 1e-9), load, 0.0)
            tip_cost, extra = self.tip_in(rpm, opening, flow, travel)
            fuel += extra
            tracking = self.tracking_cost(start, end, travel, band)
            if starting:
                rev_time, rev_fuel = self.spin_up(rpm, density)
                elapsed += rev_time
                fuel += rev_fuel
                tracking += self.tracking_cost(start, start, rev_time, band)
            costs = (
                (tracking + self.time_weight * elapsed) / self.time_scale
                + self.fuel_weight * fuel / self.fuel_scale
                + self.rev_cost(rpm, np.maximum(rpm, end * factor), travel)
                + self.lug_cost(rpm, load, slip)
                + tip_cost
            )
            heads = np.where(
                end < lock, self._launch_node(option, cols[k]), self._node(1, cols[k])
            )
            yield Edges(
                self._launch_node(option, rows[k]),
                heads,
                costs,
                elapsed,
                fuel,
                load,
                np.zeros(len(k)),
                force[k],
                np.ones(len(k)),
            )

    def _segment(
        self,
        length: float,
        loads: Loads,
        headwind: float,
        band: Band | None,
        ends_route: bool,
        stop_at_end: bool,
        wait: Wait | None,
        curvature: float,
        grip_scale: float,
        pairs: SpeedPairs,
        *,
        starting: bool,
    ) -> Edges:
        """Edges of one interval between some pairs of speeds."""
        v0, v1, rows, cols = pairs
        mean_speed = (v0 + v1) / 2
        vehicle = self.vehicle
        engine = vehicle.engine
        density = loads.density
        efficiency = vehicle.drivetrain.efficiency
        idle_flow = float(self.engine.idle_fuel(density))
        grip = vehicle.chassis.grip_coefficient * loads.normal_n * grip_scale
        brake_capacity = min(grip, vehicle.chassis.brake_limit_mps2 * self.mass)
        air_speed = mean_speed + headwind
        aero_force = (
            0.5
            * loads.density
            * vehicle.chassis.drag_area_m2
            * air_speed
            * abs(air_speed)
        )
        acceleration = (v1**2 - v0**2) / (2 * length)
        force = (
            self.inertial_mass * acceleration
            + loads.grade_n
            + loads.rolling_n
            + aero_force
        )
        traction, front = drive_limits(
            vehicle.chassis, loads.normal_n, loads.grade_n, self.mass, acceleration
        )
        traction *= grip_scale
        duration = np.divide(
            length,
            mean_speed,
            out=np.zeros_like(mean_speed),
            where=mean_speed > 0,
        )
        allowed = (
            (duration > 0)
            & (duration + (wait.seconds if wait else 0) <= self.edge_time_limit_s)
            & (force >= -brake_capacity)
        )
        if stop_at_end:
            allowed &= v1 == STOP_SPEED
        if ends_route and self.settings.finish == "stop":
            allowed &= v1 == STOP_SPEED
        elif ends_route:
            allowed &= v1 >= self.finish_min - 1e-8
        else:
            allowed &= v1 > 0
        # Drop the pairs no gear can drive before the work per gear.
        strongest = self.clutch_torque_limit * self.wheel_torque_ratios[0] * efficiency
        k = np.flatnonzero(allowed & (force <= np.minimum(traction, strongest) + 1e-6))
        v0, v1, rows, cols, mean_speed, acceleration, force, traction, front = (
            values[k]
            for values in (
                v0,
                v1,
                rows,
                cols,
                mean_speed,
                acceleration,
                force,
                traction,
                front,
            )
        )
        duration, allowed = duration[k], allowed[k]
        tracking = self.tracking_cost(v0, v1, duration, band)
        base_cost = (tracking + self.time_weight * duration) / self.time_scale
        if curvature:
            _, fraction = self.corner_load(v0, v1, curvature, grip)
            capacity = self._corner_force_limit(fraction, curvature, grip)
            allowed &= abs(force) <= capacity
            traction = np.minimum(traction, capacity)
            base_cost += self._corner_cost(fraction, duration)
        blocks = []
        valid_open = allowed & (force <= 0)
        coasting = np.flatnonzero(valid_open)
        coast_fuel = idle_flow * duration
        coast_costs = (
            base_cost
            + self.fuel_weight * coast_fuel / self.fuel_scale
            + self.brake_cost(-force, brake_capacity, duration)
        )
        for gear in range(1, self.gear_count + 1):
            for prior in range(1, self.gear_count + 1):
                clicks = abs(gear - prior)
                keep = (
                    duration[coasting] >= clicks * vehicle.drivetrain.click_time_s
                    if clicks
                    else slice(None)
                )
                k = coasting[keep]
                costs = coast_costs[k] + clicks * SHIFT_COST_S / self.time_scale
                zeros = np.zeros(len(k))
                blocks.append(
                    Edges(
                        self._coast_node(prior, rows[k]),
                        self._node(-gear, cols[k]),
                        costs,
                        duration[k],
                        coast_fuel[k],
                        zeros,
                        -force[k],
                        zeros,
                        np.ones(len(k)),
                    )
                )
            ratio = self.wheel_torque_ratios[gear - 1]
            factor = self.rpm_factors[gear - 1]
            rpm = mean_speed * factor
            # Damp high-RPM drive near the governor.
            governor = np.clip((engine.redline_rpm - rpm) / 150, 0, 1)
            crank_torque = self.crank_inertia * ratio * acceleration + self._drag(rpm)
            usable_rpm = (
                (v0 * factor <= engine.redline_rpm)
                & (v1 * factor <= engine.redline_rpm)
                & ((v0 * factor >= engine.idle_rpm) | (force <= 0))
                & ((rpm >= 1.15 * engine.idle_rpm) | (force <= 0) | (gear == 1))
            )
            if not usable_rpm.any():
                continue
            full = self.engine.torque(1.0, rpm, density)
            modes = [gear, -gear] + [
                prior for prior in (gear - 1, gear + 1) if 1 <= prior <= self.gear_count
            ]
            for prior in modes:
                if prior == gear:
                    delay = work = 0.0
                else:
                    delay, work, _, _ = self.engagement(
                        gear, v0, prior if prior > 0 else None
                    )
                shifting = prior > 0 and prior != gear
                engaged = np.maximum(0, duration - delay)
                share = np.divide(
                    engaged, duration, out=np.zeros_like(duration), where=duration > 0
                )
                valid = allowed & usable_rpm & (engaged > 0)
                if shifting:
                    # Leave a complete engagement interval before another
                    # spatial control boundary, especially near a standing start.
                    valid &= (v0 * factor >= 1.15 * engine.idle_rpm) & (engaged >= 0.35)
                required = np.divide(
                    force + work / length,
                    share,
                    out=np.zeros_like(force),
                    where=share > 0,
                )
                demand = (
                    required
                    / ratio
                    * np.where(required >= 0, 1 / efficiency, efficiency)
                    + crank_torque
                )
                valid &= (
                    (required <= traction)
                    & ((required <= 0) | (front >= 0))
                    & (np.abs(demand - crank_torque) <= self.clutch_torque_limit)
                    & (demand <= full * governor + 1e-9)
                )
                k = np.flatnonzero(valid)
                if not len(k):
                    continue
                demand, rpm_k = demand[k], rpm[k]
                shaft, load, flow = self.engine.operate(rpm_k, demand, density)
                wheel = shaft - crank_torque[k]
                drive = wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency)
                work_k = work[k] if np.ndim(work) else work
                share_k = share[k]
                net_drive = drive * share_k - work_k / length
                brakes = np.maximum(0, net_drive - force[k])
                keep = (brakes <= brake_capacity + 1e-9) & (drive <= traction[k] + 1e-9)
                if curvature:
                    keep &= abs(drive) <= capacity[k] + 1e-9
                keep &= np.abs(wheel) <= self.clutch_torque_limit + 1e-9
                keep &= (drive <= 0) | (front[k] >= 0)
                if prior < 0:
                    # Braking through re-engagement matches braking declutched
                    # and engaging in the next interval, so omit it to bound the graph.
                    keep &= brakes <= 1e-9
                delay_k = delay[k] if np.ndim(delay) else delay
                duration_k = duration[k]
                fuel = flow * engaged[k] + idle_flow * np.minimum(duration_k, delay_k)
                tip_cost = 0.0
                if prior != gear:
                    # The throttle was closed for the shift or the glide.
                    tip_cost, extra = self.tip_in(
                        np.maximum(v0[k] * factor, engine.idle_rpm),
                        load,
                        flow,
                        engaged[k],
                    )
                    fuel = fuel + extra
                costs = (
                    base_cost[k]
                    + self.fuel_weight * fuel / self.fuel_scale
                    + self.brake_cost(brakes, brake_capacity, duration_k)
                    + self.rev_cost(v0[k] * factor, v1[k] * factor, duration_k)
                    + self.lug_cost(rpm_k, load, engaged[k])
                    + tip_cost
                )
                if shifting:
                    costs = costs + SHIFT_COST_S / self.time_scale
                elif prior < 0:
                    # Re-engaging after a declutched glide completes one clutch
                    # cycle: a rider-effort and wear cost, like a start-up cost.
                    costs = costs + self.clutch_penalty / self.fuel_scale
                blocks.append(
                    Edges(
                        self._node(prior, rows[k][keep]),
                        self._node(gear, cols[k][keep]),
                        costs[keep],
                        duration_k[keep],
                        fuel[keep],
                        load[keep],
                        brakes[keep],
                        net_drive[keep],
                        np.ones(int(keep.sum())),
                    )
                )
        blocks.extend(
            self._launch_edges(
                v0,
                v1,
                rows,
                cols,
                acceleration,
                force,
                duration,
                allowed,
                traction,
                front,
                density,
                band,
                starting,
            )
        )
        edges = _join_edges(blocks)
        if wait:
            edges = replace(
                edges,
                costs=edges.costs
                + self.time_weight * wait.seconds / self.time_scale
                + self.fuel_weight * wait.fuel_kg / self.fuel_scale,
                time_s=edges.time_s + wait.seconds,
                fuel_kg=edges.fuel_kg + wait.fuel_kg,
            )
        return edges

    def _grid_segment(
        self, segment: tuple, starts: bytes, ends: bytes, starting: bool
    ) -> Edges:
        """Edges of one interval between the grid speeds its ends allow.

        ``starts`` and ``ends`` hold a row of ``allowed`` each, as cache keys.
        """
        rows, cols = (
            np.flatnonzero(np.frombuffer(row, dtype=bool)) for row in (starts, ends)
        )
        rows, cols = np.repeat(rows, len(cols)), np.tile(cols, len(rows))
        pairs = self.speeds[rows], self.speeds[cols], rows, cols
        return self._segment(*segment, pairs, starting=starting)

    def build(self, progress: ProgressCallback | None = None) -> Edges | None:
        size = self.layer_size
        blocks = []
        transition_count = 0
        reachable = np.zeros((len(self.stations), size), dtype=bool)
        reachable[0, self.source] = True
        if (
            self.settings.start_speed_mps * self.rpm_factors[0]
            < self.vehicle.engine.idle_rpm
        ):
            starts = self._launch_node(
                np.arange(len(self.launch_rpms)), self.source % self.speed_count
            )
            reachable[0, starts] = True
            blocks.append(_free_edges(np.full(len(starts), self.source), starts))
        # Steady stretches repeat the same interval.
        shared_segment = lru_cache(maxsize=12)(self._grid_segment)
        # The size projection needs only the glides that start in its first
        # intervals. The rest, the slow part, waits until it has passed, so an
        # oversized grid fails in seconds instead of after every glide.
        projected = max(20, len(self.segments) // 20)
        glides = self.all_glides(0, min(projected, len(self.segments)))
        glide_layers = None if glides is None else glides.tails // size
        graph = StageProgress(progress, "graph", len(self.segments))
        for index in range(len(self.segments)):
            if index >= projected:
                # Project the final size early so an oversized grid fails fast.
                if transition_count / index * len(self.segments) > MAX_TRANSITIONS:
                    raise GridTooLarge(
                        "The optimization grid is too large. Increase the distance or speed step, or shorten the route."
                    )
                if index == projected:
                    rest = self.all_glides(projected, progress=progress)
                    if rest is not None:
                        # Later glides start later, so the tails stay in order.
                        glides = rest if glides is None else _join_edges([glides, rest])
                        glide_layers = glides.tails // size
                graph.advance(index)
            active_nodes = np.flatnonzero(reachable[index, : self.physical_nodes])
            if (
                not len(active_nodes)
                and not reachable[index, self.launch_nodes :].any()
            ):
                continue
            if index in self.waits or index in self.signal_stations:
                stopped_speed = int(np.argmin(abs(self.speeds - STOP_SPEED)))
                sources = np.flatnonzero(reachable[index, : self.physical_nodes])
                sources = sources[sources % self.speed_count == stopped_speed]
                targets = self._launch_node(
                    np.arange(len(self.launch_rpms)), stopped_speed
                )
                if len(sources):
                    tails = np.repeat(sources, len(targets)) + index * size
                    heads = np.tile(targets, len(sources)) + index * size
                    blocks.append(_free_edges(tails, heads))
                    reachable[index, targets] = True
            # Share each unpowered edge between coupled and already-open
            # sources. The auxiliary node only has outgoing coast edges.
            coast_nodes = self.physical_nodes + active_nodes % (
                self.gear_count * self.speed_count
            )
            reachable[index, coast_nodes] = True
            blocks.append(
                _free_edges(active_nodes + index * size, coast_nodes + index * size)
            )
            transition_count += len(active_nodes)
            block = shared_segment(
                self.segments[index],
                self.allowed[index].tobytes(),
                self.allowed[index + 1].tobytes(),
                index == 0 and self.settings.start_speed_mps == 0,
            )
            candidates = [
                replace(
                    block,
                    tails=block.tails + index * size,
                    heads=block.heads + (index + 1) * size,
                )
            ]
            if glides is not None:
                low, high = np.searchsorted(glide_layers, [index, index + 1])
                candidates.append(glides.take(slice(low, high)))
            for candidate in candidates:
                active = reachable[index][candidate.tails - index * size]
                if self.submeter_launch:
                    landing = candidate.heads % self.speed_count
                    if index == 0:
                        active &= (candidate.span == 1) & self.half_launch_speeds[
                            landing
                        ]
                    else:
                        active &= self.regular_speeds[landing]
                    if index == 1:
                        # Split the initial acceleration hold for integration.
                        # Once one metre has elapsed, each station can choose anew.
                        speed_in = self.speeds[candidate.tails % self.speed_count]
                        speed_out = self.speeds[landing]
                        active &= (candidate.span == 1) & (
                            abs(speed_out**2 - 2 * speed_in**2) < 1e-7
                        )
                if not active.any():
                    continue
                kept = candidate.take(active)
                transition_count += len(kept.tails)
                if transition_count > MAX_TRANSITIONS:
                    raise GridTooLarge(
                        "The optimization grid is too large. Increase the distance or speed step, or shorten the route."
                    )
                layers, local = np.divmod(kept.heads, size)
                reachable[layers, local] = True
                blocks.append(kept)
        final = len(self.stations) - 1
        graph.finish()
        if not reachable[final].any():
            last = int(np.flatnonzero(reachable.any(axis=1))[-1])
            self.unreachable_reason = self.describe_gap(last)
            return None
        terminal = np.flatnonzero(reachable[final]) + final * size
        blocks.append(_free_edges(terminal, np.full(len(terminal), self.sink), span=1))
        return _join_edges(blocks)

    def describe_gap(self, index: int) -> str:
        left, right = self.stations[index : index + 2]
        road = self.interval_road(left, right)
        nearby = [
            f"{event.kind.replace('_', ' ')} at {event.distance_m:.2f} m"
            for event in self.route.events
            if left - 25 <= event.distance_m <= right + 25
        ]
        if self.segments[index][5] or (
            right == self.route.length and self.settings.finish == "stop"
        ):
            cause = "No incoming speed on the grid can brake to the required stop."
        elif right == self.route.length:
            cause = f"No path reaches the required finish speed ({self.finish_min * 3.6:g} km/h minimum)."
        elif index == 0 or nearby:
            cause = "No reachable speed and gear can complete this interval under the launch, braking and grid limits."
        else:
            cause = "No reachable speed and gear can complete this interval under the vehicle and grid limits."
        band = (
            "/".join(
                f"{speed * 3.6:g}"
                if speed is not None and np.isfinite(speed)
                else "none"
                for speed in road.band
            )
            + " km/h"
            if road.band and self.targets
            else "disabled"
        )
        events = ", ".join(nearby) or "none"
        # A sliver interval would round both endpoints to the same text.
        digits = ".2f" if right - left >= 0.1 else ".4f"
        return (
            f"Station {right:{digits}} m is unreachable from {left:{digits}} m "
            f"({right - left:.3f} m interval, grade {road.grade_sin:+.1%}, "
            f"speed band {band}, nearby events: {events}). {cause}"
        )

    def interval_road(self, left: float, right: float) -> LocalRoad:
        road = self.route.at((left + right) / 2)
        curvature = self.route.series["curvature_per_m"]
        first, last = bisect_right(curvature.x, left), bisect_left(curvature.x, right)
        road = replace(
            road,
            curvature_per_m=max(
                curvature.at(left)[0], curvature.at(right)[0], *curvature.y[first:last]
            ),
        )
        elevations = self.route.series["elevation_m"]
        if elevations.x[bisect_right(elevations.x, left)] >= right:
            return road
        a, b = elevations.at(left)[0], elevations.at(right)[0]
        return replace(road, grade_sin=(b - a) / (right - left))


def _edge_row(
    edges: Edges,
    edge: int,
    index: int,
    v0: float,
    v1: float,
    previous_gear: int,
    gear: int,
) -> PlanRow:
    values = (
        float(getattr(edges, name)[edge])
        for name in ("time_s", "fuel_kg", "load", "brake_n", "drive_n")
    )
    return PlanRow(index, v0, v1, previous_gear, gear, *values)


def _path_rows(model: RouteModel, edges: Edges, path: np.ndarray) -> list[PlanRow]:
    """Per-interval rows of a solver path, expanding multi-interval glides."""
    size = model.layer_size
    rows, node = [], model.source
    coast_origin = None
    for edge in path[:-1]:
        tail, head = int(edges.tails[edge]), int(edges.heads[edge])
        start, signed_span = tail // size, int(edges.span[edge])
        span = abs(signed_span)
        if tail != node or head // size != start + span:
            raise RuntimeError("The solver returned a discontinuous route plan.")
        if span == 0:
            coast_origin = tail if head % size < model.launch_nodes else None
            node = head
            continue
        v0, previous_gear = model.decode(tail if coast_origin is None else coast_origin)
        coast_origin = None
        v1, engaged_gear = model.decode(head)
        if signed_span < 0:
            rows.extend(
                model.expand_shift(
                    start,
                    span,
                    v0,
                    v1,
                    previous_gear,
                    engaged_gear,
                )
            )
        elif span == 1:
            rows.append(
                _edge_row(edges, edge, start, v0, v1, previous_gear, engaged_gear)
            )
        elif 0 < engaged_gear != previous_gear > 0:
            rows.extend(
                model.expand_gear_shift(
                    start, span, v0, v1, previous_gear, engaged_gear
                )
            )
        else:
            rows.extend(
                model.expand_glide(
                    start,
                    span,
                    v0,
                    v1,
                    previous_gear,
                    engaged_gear,
                    pull=edges.load[edge] > 0,
                )
            )
        node = head
    if edges.tails[path[-1]] != node or edges.heads[path[-1]] != model.sink:
        raise RuntimeError("The solver route plan did not reach its terminal state.")
    return rows


def _plan_result(
    model: RouteModel, rows: list[PlanRow], signal_waits: dict[int, Wait] | None = None
) -> dict[str, Any]:
    """Serialize per-interval rows and derive the summaries from them.

    ``signal_waits`` holds the red lights this trip met, by station.
    """
    waits = {**model.waits, **(signal_waits or {})}
    vehicle, engine = model.vehicle, model.vehicle.engine
    time = fuel = slip_s = slip_j = 0.0
    acceleration_to_50 = None
    tracking = Tracking() if model.targets else None
    energy = dict.fromkeys(
        ("drive_j", "aero_j", "rolling_j", "grade_j", "brake_j"), 0.0
    )
    plan, telemetry, rpm_trace, shifts = [], [], [], []
    peak_speed = model.settings.start_speed_mps
    if [row.index for row in rows] != list(range(len(model.segments))):
        raise RuntimeError("The solver did not cover every route interval once.")
    for row in rows:
        index, v0, v1 = row.index, row.v0, row.v1
        previous_mode, mode, phase = row.previous_gear, row.gear, row.phase
        load, brake, drive = row.load, row.brake_n, row.drive_n
        wait = waits.get(index)
        wait_s, wait_fuel = (wait.seconds, wait.fuel_kg) if wait else (0.0, 0.0)
        engine_off_wait = wait is not None and wait.engine_off
        duration = row.time_s - wait_s
        left, right = model.stations[index : index + 2]
        shifting = phase is not None and phase.crank_rpm is not None
        # The clutch may close partway through a shift, or only as it ends.
        clutch = mode > 0 and (
            phase is None
            or phase.locks_at_s is not None
            and phase.locks_at_s < duration
        )
        gear = model.selected_gear(mode)
        previous_gear = model.selected_gear(previous_mode)
        clicks = abs(gear - previous_gear)
        click_time = (
            vehicle.drivetrain.shift_time_s
            if clutch
            else vehicle.drivetrain.click_time_s
        )
        if phase and phase.click_at_s is not None:
            click_time = phase.click_at_s
        if (clutch and clicks > 1) or clicks * click_time > duration:
            raise RuntimeError(
                "The selected route plan has an infeasible sequential gear change."
            )
        road = model.interval_road(left, right)
        length, mid_speed = right - left, (v0 + v1) / 2
        loads = road_loads(road, vehicle, mid_speed, model.mass)
        brake_fraction = brake / min(
            model.road["grip"][index],
            model.mass * vehicle.chassis.brake_limit_mps2,
        )
        factor = model.rpm_factors[gear - 1]
        rpm = max(engine.idle_rpm, mid_speed * factor) if clutch else engine.idle_rpm
        if shifting and not clutch:
            rpm = sum(phase.crank_rpm) / 2
        option = model.launch_option(previous_mode)
        launch_rpm = None if option is None else model.launch_rpms[option]
        launch = launch_rpm is not None
        delay = 0.0
        sync_time = phase.sync_s if phase else 0.0
        heat = phase.heat_j if phase else 0.0
        if launch and index == 0 and model.settings.start_speed_mps == 0:
            delay, _ = model.spin_up(launch_rpm, loads.density)
        if shifting and clutch:
            delay = phase.locks_at_s
        elif clutch and not launch and mode != previous_mode:
            delay, _, heat, sync_time = map(
                float,
                model.engagement(
                    gear, v0, previous_mode if previous_mode > 0 else None
                ),
            )
        lock_time = delay
        motion_time = duration - delay if launch else duration
        acceleration = (v1 - v0) / motion_time
        if launch:
            lock_speed = launch_rpm / factor
            lock_time = (
                delay + (lock_speed - v0) / acceleration
                if v1 >= lock_speed
                else float("inf")
            )
            launch_slip = max(0, min(duration, lock_time) - delay)
            launch_torque = drive / (
                model.wheel_torque_ratios[0] * vehicle.drivetrain.efficiency
            ) + model._drag(0.0)
            slip_start = v0 * factor
            slip_end = min(launch_rpm, v1 * factor)
            heat += (
                launch_torque
                * max(0, launch_rpm - (slip_start + slip_end) / 2)
                * RPM_TO_RAD_S
                * launch_slip
            )
            rpm = max(rpm, launch_rpm)
        else:
            launch_slip = 0.0
        slip_duration = min(duration, sync_time + launch_slip)
        slip_s += slip_duration
        slip_j += heat

        def position(offset: float) -> float:
            if offset == duration:
                return right
            if launch:
                offset = max(0, offset - delay)
            return left + v0 * offset + 0.5 * acceleration * offset**2

        direction = 1 if gear > previous_gear else -1
        for click, next_gear in enumerate(
            range(previous_gear + direction, gear + direction, direction), 1
        ):
            shift_time = click * click_time
            shifts.append(
                {
                    "distance_m": position(min(duration, shift_time)),
                    "time_s": time + wait_s + shift_time,
                    "gear": next_gear,
                }
            )

        def interval_rpm(offset: float) -> float:
            if not clutch:
                return phase.crank_rpm[1] if shifting else engine.idle_rpm
            floor = launch_rpm if launch else engine.idle_rpm
            if launch:
                offset = max(0, offset - delay)
            return max(floor, (v0 + acceleration * offset) * factor)

        rpm_points = []
        if wait_s:
            wait_rpm = 0.0 if engine_off_wait else engine.idle_rpm
            rpm_trace.extend(
                [
                    {
                        "distance_m": left,
                        "time_s": time,
                        "rpm": wait_rpm,
                        "clutch": False,
                        "speed_mps": 0.0,
                    },
                    {
                        "distance_m": left,
                        "time_s": time + wait_s,
                        "rpm": wait_rpm,
                        "clutch": False,
                        "speed_mps": 0.0,
                    },
                ]
            )
        if shifting:
            rpm_points.append((0.0, phase.crank_rpm[0], False))
        elif delay:
            free_start = (
                max(engine.idle_rpm, v0 * model.rpm_factors[previous_mode - 1])
                if previous_mode > 0 and not launch
                else engine.idle_rpm
            )
            rpm_points.append((0.0, free_start, False))
        if clutch or not shifting:
            rpm_points.append(
                (delay, interval_rpm(delay), clutch and delay >= lock_time)
            )
        if delay < lock_time < duration:
            rpm_points.append((lock_time, interval_rpm(lock_time), True))
        rpm_points.append(
            (duration, interval_rpm(duration), clutch and duration >= lock_time)
        )
        if phase and phase.locks_at_s == duration:
            rpm_points.append((duration, v1 * factor, True))
        for offset, point_rpm, locked in rpm_points:
            moving = max(0, offset - delay) if launch else offset
            rpm_trace.append(
                {
                    "distance_m": position(offset),
                    "time_s": time + wait_s + offset,
                    "rpm": point_rpm,
                    "clutch": locked,
                    "speed_mps": v0 + acceleration * moving,
                }
            )
        if acceleration_to_50 is None and v0 < 50 / 3.6 <= v1:
            acceleration_to_50 = (
                time
                + wait_s
                + (delay if launch else 0)
                + (50 / 3.6 - v0) / acceleration
            )
        peak_speed = max(peak_speed, v1)
        if tracking and road.band:
            tracking.add(road.band, v0, v1, motion_time)
            if launch and delay:
                tracking.add(road.band, v0, v0, delay)
        aero, rolling, grade = (
            force * length for force in (loads.aero_n, loads.rolling_n, loads.grade_n)
        )
        energy["aero_j"] += aero
        energy["rolling_j"] += rolling
        energy["grade_j"] += grade
        energy["brake_j"] += brake * length
        energy["drive_j"] += drive * length
        controls = {
            "gear": gear,
            "clutch": clutch,
            "shifting": shifting and not clutch,
            "rpm": rpm,
            "load": load,
            "brake": brake_fraction,
            "fuel_kg_s": max(0.0, row.fuel_kg - wait_fuel) / max(duration, 1e-9),
        }
        grip = model.road["grip"][index]
        lateral, lateral_fraction = model.corner_load(
            v0, v1, road.curvature_per_m, grip
        )
        controls.update(
            wet_road=model.wet_road[index],
            effective_grip_coefficient=vehicle.chassis.grip_coefficient
            * model.road["grip_scale"][index],
            lateral_accel_mps2=lateral,
            lateral_grip_fraction=lateral_fraction,
            combined_grip_fraction=float(
                np.hypot(
                    lateral_fraction,
                    (drive - brake) / grip,
                )
            ),
        )
        if wait_s:
            idle_rpm = 0.0 if engine_off_wait else engine.idle_rpm
            telemetry.append(
                {
                    "distance_m": left,
                    "time_s": time,
                    "speed_mps": 0.0,
                    "fuel_kg": fuel,
                    "gear": gear,
                    "clutch": False,
                    "shifting": False,
                    "rpm": idle_rpm,
                    "load": 0.0,
                    "brake": 0.0,
                    "lateral_accel_mps2": 0.0,
                    "lateral_grip_fraction": 0.0,
                    "combined_grip_fraction": 0.0,
                    "fuel_kg_s": 0.0 if engine_off_wait else wait_fuel / wait_s,
                }
            )
        telemetry.append(
            {
                "distance_m": left,
                "time_s": time + wait_s,
                "speed_mps": v0,
                "fuel_kg": fuel + wait_fuel,
                **controls,
                "rpm": rpm_points[0][1],
            }
        )
        plan.append(
            {
                "start_distance_m": left,
                "end_distance_m": right,
                "start_time_s": time,
                "start_speed_mps": v0,
                "end_speed_mps": v1,
                "duration_s": row.time_s,
                "motion_duration_s": duration,
                "event_wait_s": wait_s,
                "engine_off_wait": engine_off_wait,
                "fuel_kg": row.fuel_kg,
                "brake_force_n": brake,
                "drive_force_n": drive,
                "clutch_slip_s": slip_duration,
                "clutch_slip_j": heat,
                "launch_rpm": launch_rpm,
                **controls,
            }
        )
        time += row.time_s
        fuel += row.fuel_kg
    finish_speed = rows[-1].v1
    telemetry[0]["gear"] = model.initial_gear
    telemetry.append(
        {
            **telemetry[-1],
            "distance_m": model.route.length,
            "time_s": time,
            "speed_mps": finish_speed,
            "fuel_kg": fuel,
            "rpm": rpm_trace[-1]["rpm"],
        }
    )
    kinetic_delta = (
        0.5
        * model.inertial_mass
        * (finish_speed**2 - model.settings.start_speed_mps**2)
    )
    waited_s = sum(wait.seconds for wait in waits.values())
    residual = energy["drive_j"] - kinetic_delta
    residual -= sum(value for key, value in energy.items() if key != "drive_j")
    if abs(residual) > 1e-7 * max(1, *map(abs, energy.values())):
        raise RuntimeError("The selected route plan violates its energy balance.")
    result = {
        "feasible": True,
        "reason": None,
        "plan": plan,
        "telemetry": telemetry,
        "rpm_trace": rpm_trace,
        "shifts": shifts,
        "summary": {
            "distance_m": model.route.length,
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / vehicle.fuel.density_kg_l,
            "max_speed_mps": peak_speed,
            "finish_speed_mps": finish_speed,
            "finish_kinetic_j": 0.5 * model.inertial_mass * finish_speed**2,
            "kinetic_delta_j": kinetic_delta,
            "acceleration_to_50_kph_s": acceleration_to_50,
            "clutch_slip_s": slip_s,
            "clutch_slip_j": slip_j,
            "event_wait_s": waited_s,
            "engine_off_wait_s": sum(
                wait.seconds for wait in waits.values() if wait.engine_off
            ),
            "event_stops": len(waits),
            "start_stop_restarts": sum(wait.engine_off for wait in waits.values()),
            "restart_fuel_l": sum(
                wait.fuel_kg for wait in waits.values() if wait.engine_off
            )
            / vehicle.fuel.density_kg_l,
            "launch_rpm": plan[0]["launch_rpm"],
            "declutched_time_s": sum(
                step["event_wait_s"]
                + (
                    0
                    if step["clutch"] or step["shifting"]
                    else step["motion_duration_s"]
                )
                for step in plan
            ),
            "clutch_engagements": sum(
                not left["clutch"] and not left["shifting"] and right["clutch"]
                for left, right in zip(plan, plan[1:])
            ),
            "energy_j": energy,
            "energy_residual_j": residual,
        },
    }
    if tracking:
        result["speed_tracking"] = {
            **asdict(tracking),
            "reference_rmse_mps": 10
            * sqrt(tracking.tracking_integral / max(1e-9, time - waited_s)),
        }
    if model.goal is not None:
        result["goal"] = {"target_s": model.goal, "difference_s": time - model.goal}
    return result


def build_graph(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent] = (),
    progress: ProgressCallback | None = None,
) -> tuple[RouteModel, Edges | None, dict[str, Any], float | None]:
    # Long routes coarsen the speed grid until the graph fits in memory.
    step, coarsened_to = settings.speed_step_mps, None
    grid_scale = 1.0
    while True:
        grid_settings = settings.model_copy(update={"speed_step_mps": step})
        model = RouteModel(route, vehicle, grid_settings, curve, grid_scale, signals)
        try:
            edges = model.build(progress)
            break
        except GridTooLarge:
            if model.interval_budget > model.minimum_intervals:
                grid_scale *= 0.65
                continue
            if step >= MAX_SPEED_STEP:
                raise
            step = min(MAX_SPEED_STEP, step * 2)
            coarsened_to = step
            grid_scale = 1.0
    metadata = {
        "step_min_m": settings.step_min_m,
        "step_max_m": settings.step_max_m,
        "interval_budget": model.interval_budget,
        "control_intervals": len(model.stations) - 1,
        "speed_step_mps": step,
    }
    return model, edges, metadata, coarsened_to


def _best_path(
    model: RouteModel,
    edges: Edges,
    progress: ProgressCallback | None = None,
    exact=True,
) -> PathSolution:
    return solve_path(
        PathProblem(
            model.source,
            model.sink,
            edges.tails,
            edges.heads,
            edges.costs,
            edges.time_s,
            edges.fuel_kg,
            model.time_limit_s,
            model.initial_fuel,
            model.time_penalty(),
            edges.tails // model.layer_size,
        ),
        progress=progress,
        exact=exact,
    )


def _build_near(
    model: RouteModel,
    route: Route,
    signals: Sequence[RouteEvent],
    step: float,
    margin: float,
    plans: Sequence[Profile],
) -> tuple[RouteModel, Edges] | None:
    """The graph of a finer speed grid near some plans, if it fits and connects."""
    settings = model.settings.model_copy(update={"speed_step_mps": step})
    while margin >= 2 * step:
        near = RouteModel(
            route,
            model.vehicle,
            settings,
            model.curve,
            signals=signals,
            corridor=Corridor(plans, margin),
        )
        try:
            edges = near.build()
        except GridTooLarge:
            margin /= 2
            continue
        return None if edges is None else (near, edges)
    return None


def _finer_steps(step: float, finest: float) -> list[tuple[float, float]]:
    """The speed step and corridor margin of each pass after a grid."""
    passes = []
    while step > finest:
        finer = max(finest, step / STEP_DIVISION)
        passes.append((finer, max(MIN_CORRIDOR, CORRIDOR_STEPS * step)))
        step = finer
    return passes


def _solve_single(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    model, edges, metadata, coarsened_to = build_graph(
        route, vehicle, settings, curve, progress=progress
    )
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**metadata, "name": "Route model", "status": "infeasible"},
        }
    path_stage = StageProgress(progress, "path", 1)
    path_stage.advance(0)
    solution = _best_path(model, edges, progress)
    path_stage.finish()
    solver = {
        **metadata,
        "name": solution.method,
        "status": solution.status,
        "transitions": len(edges.tails),
    }
    if solution.detail is not None:
        solver["detail"] = solution.detail
    if solution.status == "infeasible":
        return {
            "feasible": False,
            "reason": "No route plan meets the vehicle, terminal and resource constraints on the solver grid.",
            "solver": solver,
        }
    if solution.path is None:
        raise RuntimeError(
            solution.detail
            or "The coupled solver stopped before finding a feasible plan."
        )
    solver.update(objective=solution.objective, best_bound=solution.best_bound)
    rows = _path_rows(model, edges, solution.path)
    passes = _finer_steps(metadata["speed_step_mps"], FINEST_SPEED_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        plan = np.array([rows[0].v0, *(row.v1 for row in rows)])
        near = _build_near(
            model, route, (), step, margin, [(np.array(model.stations), plan)]
        )
        if near is None:
            continue
        finer = _best_path(*near, exact=False)
        if finer.path is None or finer.objective >= solver["objective"]:
            continue
        model, edges = near
        rows = _path_rows(model, edges, finer.path)
        solver.update(
            status="feasible",
            objective=finer.objective,
            best_bound=None,
            grid_objective=solution.objective,
            control_intervals=len(model.stations) - 1,
            finest_speed_step_mps=step,
        )
    finer_stage.finish()
    if coarsened_to is not None:
        note = (
            f"The route needed a coarser {coarsened_to:g} m/s speed grid to fit in "
            "memory."
        )
        solver["detail"] = " ".join(filter(None, [note, solver.get("detail")]))
    result = _plan_result(model, rows)
    summary = result["summary"]
    if (
        summary["fuel_kg"] > model.initial_fuel + 1e-8
        or summary["travel_time_s"] > model.time_limit_s + 1e-7
    ):
        raise RuntimeError("The selected route plan violates its time or fuel limit.")
    return {**result, "solver": solver}


def signal_events(route: Route) -> list[RouteEvent]:
    candidates = sorted(
        (event for event in route.events if event.is_uncertain),
        key=lambda event: event.distance_m,
    )
    signals = []
    for light in candidates:
        if not signals or light.distance_m - signals[-1].distance_m > 30:
            signals.append(light)
    kept = {id(light) for light in signals}
    for light in candidates:
        if id(light) not in kept and light.wave is not None:
            raise ValueError(
                f"The light at {light.distance_m:g} m in wave {light.wave} is "
                "within 30 m of another light; move it or take it out of the wave"
            )
    return signals


def solve(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    *,
    curve: TorqueCurve | None = None,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    """Plan a route. Its events move to the checkpoint grid first."""
    route = grid_route(route, settings.step_min_m)
    curve = curve or estimate_curve(vehicle.engine)
    signals = signal_events(route)
    if not signals:
        return _solve_single(route, vehicle, settings, curve, progress)
    return _solve_signals(route, vehicle, settings, curve, signals, progress)


def _expected_goal(model: RouteModel, time: float) -> dict[str, Any]:
    """Expected arrival against the target; empty when no target is set."""
    if model.goal is None:
        return {}
    return {"goal": {"target_s": model.goal, "difference_s": time - model.goal}}


def _light_policy(model: RouteModel, edges: Edges) -> CyclePolicy:
    settings = model.settings
    stopped = (
        model.speeds[np.arange(model.layer_size) % model.speed_count] == STOP_SPEED
    )

    def open_launch(tail: np.ndarray, head: np.ndarray) -> np.ndarray:
        # At an open light the rider can also creep through in first gear.
        in_first = tail // model.speed_count % model.gear_count == 0
        return (head < model.launch_nodes) | in_first

    return CyclePolicy(
        PolicyGraph(
            edges, model.layer_size, model.source, model.sink, stopped, open_launch
        ),
        model.stations,
        model.speeds[np.arange(model.layer_size) % model.speed_count],
        model.timed_signals,
        settings.stop_deceleration_mps2,
        settings.signal_bucket_s,
    )


def _trip_profiles(
    model: RouteModel, edges: Edges, policy: CyclePolicy, decisions: list
) -> list[Profile]:
    """Speeds of sampled trips through the lights."""
    seed = model.settings.signal_seed
    stations = np.array(model.stations)
    profiles = {}
    for i in range(CORRIDOR_TRIPS):
        path, _, _ = policy.follow(decisions, np.random.default_rng(seed + i))
        if path.tobytes() not in profiles:
            layers, local = np.divmod(edges.tails[path], model.layer_size)
            profiles[path.tobytes()] = (
                stations[layers],
                model.speeds[local % model.speed_count],
            )
    return list(profiles.values())


def _solve_signals(
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    signals: Sequence[RouteEvent],
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    model, edges, metadata, coarsened = build_graph(
        route, vehicle, settings, curve, signals, progress=progress
    )
    solver = {
        **metadata,
        "name": "Backward signal cycle policy",
        "detail": (
            "Signal states can affect controls at the first station within visibility. "
            "Pooled-label search and SCIP are skipped."
        ),
    }
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**solver, "status": "infeasible"},
        }
    if coarsened:
        solver["detail"] += f" The speed grid was coarsened to {coarsened:g} m/s."
    for name, count, speed in model.wave_summaries:
        solver["detail"] += (
            f" Wave {name} syncs {count} lights at {speed * 3.6:.1f} km/h."
        )
    policy = _light_policy(model, edges)
    fallback = [
        f"{model.stations[light.base.station]:g} m"
        for light in model.timed_signals
        if not light.cycle
    ]
    if fallback:
        solver["detail"] += (
            " Binary fallback at "
            + ", ".join(fallback)
            + " to bound the joint clock state count."
        )
    selected, diagnostic = price_policy(
        policy,
        model.time_limit_s,
        model.initial_fuel,
        model.goal,
        progress=progress,
    )
    if selected is None:
        if diagnostic is None:
            reveal = policy.dead_reveal
            distance = model.stations[reveal]
            reason = (
                f"No shared policy can reach all possible signal outcomes at "
                f"the {distance:.2f} m visibility station. Check nearby stops, "
                f"visibility, and the braking and speed grid limits. "
                f"{model.describe_gap(max(0, reveal - 1))}"
            )
        else:
            elapsed, _, worst_fuel = diagnostic
            reason = (
                f"No priced policy meets the resource limits. The last candidate "
                f"takes {elapsed:.1f} s on average (safety bound {model.time_limit_s:.1f} s) "
                f"and uses up to {worst_fuel / vehicle.fuel.density_kg_l:.3f} L."
            )
        return {
            "feasible": False,
            "reason": reason,
            "solver": {**solver, "status": "infeasible"},
        }

    passes = _finer_steps(metadata["speed_step_mps"], FINEST_LIGHT_STEP)
    finer_stage = StageProgress(progress, "finer", len(passes))
    for done, (step, margin) in enumerate(passes):
        finer_stage.advance(done)
        trips = _trip_profiles(model, edges, policy, selected[3])
        near = _build_near(model, route, signals, step, margin, trips)
        if near is None:
            continue
        finer_policy = _light_policy(*near)
        finer, _ = price_policy(
            finer_policy,
            near[0].time_limit_s,
            near[0].initial_fuel,
            near[0].goal,
            prices=selected[4:],
        )
        if finer is None or finer[0] >= selected[0]:
            continue
        solver.setdefault("grid_objective", selected[0])
        solver.update(
            control_intervals=len(near[0].stations) - 1, finest_speed_step_mps=step
        )
        (model, edges), policy, selected = near, finer_policy, finer
    finer_stage.finish()
    score, time, fuel, decisions, time_price, fuel_price = selected
    priced = bool(time_price or fuel_price or (model.goal and time > model.goal))
    solver.update(
        status="feasible" if priced or "grid_objective" in solver else "optimal",
        transitions=len(edges.tails),
    )
    if priced:
        solver["detail"] += (
            " The arrival target, safety time bound and fuel limit use priced policy candidates."
        )
    return _cycle_result(
        model, edges, policy, decisions, solver, score, time, fuel, progress
    )


def _cycle_result(
    model: RouteModel,
    edges: Edges,
    policy: CyclePolicy,
    decisions: list,
    solver: dict[str, Any],
    score: float,
    time: float,
    fuel: float,
    progress: ProgressCallback | None = None,
) -> dict[str, Any]:
    settings = model.settings
    density = model.vehicle.fuel.density_kg_l
    totals = np.empty((settings.signal_draws, 3))
    saved, opened, worst = [], None, None
    worst_score = -float("inf")
    draws = StageProgress(progress, "draws", settings.signal_draws)
    for i in range(settings.signal_draws):
        draws.advance(i)
        seed = (settings.signal_seed + i) % 2**32
        path, waits, signals = policy.follow(decisions, np.random.default_rng(seed))
        wait_time = sum(row[1] for row in waits)
        wait_fuel = sum(row[2] for row in waits)
        base_score = (
            edges.costs[path].sum()
            + model.time_weight * wait_time / model.time_scale
            + model.fuel_weight * wait_fuel / model.fuel_scale
        )
        totals[i] = (
            edges.time_s[path].sum() + wait_time,
            (edges.fuel_kg[path].sum() + wait_fuel) / density,
            base_score,
        )
        sample = (seed, path, waits, signals, base_score)
        saved.append(sample)
        if opened is None and all(
            signal["arrival_colour"] == "green" for signal in signals
        ):
            opened = sample
        if base_score > worst_score:
            worst, worst_score = sample, base_score
        draws.advance(i + 1)
    draws.finish()

    if opened is None:
        seed = (settings.signal_seed + settings.signal_draws) % 2**32
        green_trip = policy.follow(
            decisions, np.random.default_rng(seed), green_only=True
        )
        if green_trip is not None:
            path, waits, timeline = green_trip
            opened = (seed, path, waits, timeline, float(edges.costs[path].sum()))
    first = _render_cycle_trace(model, edges, saved[0], solver)
    return {
        **first,
        "solver": {**solver, "objective": score},
        "expected": {
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / density,
            "score": score,
            "evaluation": "The backward pass averages the observed signal cycles. The spread comes from seeded policy replays.",
            **_expected_goal(model, time),
        },
        "signal_replay": _pack_cycle_draws(model, edges, saved),
        "signal_spread": signal_spread(totals),
        "scenarios": {
            "sampled": first,
            "all_green": _render_cycle_trace(model, edges, opened, solver),
            "worst": _render_cycle_trace(model, edges, worst, solver),
        },
    }


def _render_cycle_trace(
    model: RouteModel, edges: Edges, sample: SampledTrip | None, solver: dict[str, Any]
) -> dict[str, Any]:
    if sample is None:
        return {
            "feasible": False,
            "reason": "The sampled policy replays did not find a trip that reached every light on green.",
        }
    seed, path, waits, signals, value = sample
    rows, signal_waits = _path_rows(model, edges, path), {}
    for station, *wait in waits:
        wait = signal_waits[station] = Wait(*wait)
        row = rows[station]
        rows[station] = replace(
            row, time_s=row.time_s + wait.seconds, fuel_kg=row.fuel_kg + wait.fuel_kg
        )
    return {
        **_plan_result(model, rows, signal_waits),
        "solver": {**solver, "objective": value},
        "signal_seed": seed,
        "signal_timeline": signals,
    }


def _pack_cycle_draws(
    model: RouteModel, edges: Edges, samples: list[SampledTrip]
) -> str:
    """Persist only the graph edges used by the replay bank."""
    used = np.unique(np.concatenate([sample[1] for sample in samples]))
    payload = {
        "speed_step_mps": model.settings.speed_step_mps,
        "grid_scale": model.grid_scale,
        "corridor": model.corridor
        and {
            "plans": [
                [axis.tolist() for axis in plan] for plan in model.corridor.plans
            ],
            "margin": model.corridor.margin,
        },
        "edges": [getattr(edges, field)[used].tolist() for field in EDGE_TYPES],
        "samples": [
            (
                seed,
                b64encode(np.searchsorted(used, path).astype("<i4").tobytes()).decode(
                    "ascii"
                ),
                waits,
                timeline,
                score,
            )
            for seed, path, waits, timeline, score in samples
        ],
    }
    return b64encode(
        compress(
            dumps(payload, separators=(",", ":"), allow_nan=False).encode(),
            compresslevel=3,
        )
    ).decode("ascii")


def signal_spread(totals: np.ndarray) -> dict[str, Any]:
    p10, p90 = np.quantile(totals, [0.1, 0.9], axis=0)
    fields = ("travel_time_s", "fuel_l", "score")
    return {
        "draws": len(totals),
        "mean": dict(zip(fields, totals.mean(axis=0), strict=True)),
        "p10": dict(zip(fields, p10, strict=True)),
        "p90": dict(zip(fields, p90, strict=True)),
    }


def replay_cycle_draw(
    result: dict[str, Any],
    index: int,
    route: Route,
    vehicle: Vehicle,
    settings: Settings,
    curve: TorqueCurve,
    *,
    draws: int | None = None,
) -> dict[str, Any]:
    archive = result.get("signal_replay")
    if not archive:
        raise ValueError("This result has no sampled signal trips.")
    payload = loads(decompress(b64decode(archive)))
    samples = payload["samples"]
    if not 0 <= index < len(samples):
        raise ValueError("The sampled trip index is outside this run.")
    if draws is not None and not 1 <= draws <= len(samples):
        raise ValueError("The requested draw count exceeds the saved sampling bank.")
    corridor = payload["corridor"]
    if corridor is not None:
        plans = [tuple(map(np.array, plan)) for plan in corridor["plans"]]
        corridor = Corridor(plans, corridor["margin"])
    model = RouteModel(
        route,
        vehicle,
        settings.model_copy(update={"speed_step_mps": payload["speed_step_mps"]}),
        curve,
        payload["grid_scale"],
        signal_events(route),
        corridor,
    )
    edges = Edges(
        *(
            np.asarray(values, dtype=EDGE_TYPES[field])
            for field, values in zip(EDGE_TYPES, payload["edges"], strict=True)
        )
    )
    seed, path, waits, timeline, score = samples[index]
    edge_ids = np.frombuffer(b64decode(path), dtype="<i4")
    trace = _render_cycle_trace(
        model, edges, (seed, edge_ids, waits, timeline, score), result["solver"]
    )
    if draws is not None:
        density = vehicle.fuel.density_kg_l
        totals = np.empty((draws, 3))
        for offset in range(draws):
            _, encoded_path, sample_waits, _, sample_score = samples[
                (index + offset) % len(samples)
            ]
            path = np.frombuffer(b64decode(encoded_path), dtype="<i4")
            totals[offset] = (
                edges.time_s[path].sum() + sum(wait[1] for wait in sample_waits),
                (edges.fuel_kg[path].sum() + sum(wait[2] for wait in sample_waits))
                / density,
                sample_score,
            )
        trace["signal_spread"] = signal_spread(totals)
    return trace
