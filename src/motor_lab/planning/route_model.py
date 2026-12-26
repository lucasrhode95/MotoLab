"""The layered speed graph of a route: every move a vehicle can make, with its cost."""

from abc import ABC, abstractmethod
from bisect import bisect_left, bisect_right
from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import replace
from functools import lru_cache
from math import ceil, sqrt
from typing import Any

import numpy as np

from ..physics.driveline import gearbox_drag, overall_ratios, rpm_per_mps
from ..physics.engine import EngineModel, cold_engine_excess
from ..physics.forces import drive_limits, road_loads
from ..physics.torque_curve import TorqueCurve
from ..progress import ProgressCallback, StageProgress
from ..road import LocalRoad, RouteLookup
from ..route import Route, RouteEvent
from ..settings import Settings
from ..units import Numeric
from ..vehicles import Vehicle
from .edges import (
    WHOLE_ROUTE,
    Corridor,
    Edges,
    Ends,
    EngineTrace,
    GridTooLarge,
    Interval,
    Moves,
    PlanRow,
    SpeedPairs,
    Wait,
    free_edges,
    join_edges,
)
from .lights.events import fixed_wait, signal_wait
from .lights.timing import time_lights
from .mesh import REFERENCE_SPEED_STEP, distance_mesh
from .score import Score

CORNER_GRIP_LIMIT = 0.80
STOP_SPEED = 0.35
LAUNCH_GRID_SPEED = 4.0  # m/s. Below this the speed grid always stays fine.
MAX_TRANSITIONS = 8_000_000
# Longest edge that holds the throttle closed or fully open, in control
# intervals. Motion is exact inside it, so speed-grid rounding happens once.
GLIDE_SEGMENTS = 12
# Stations whose glides are computed together. Small arrays stay in the CPU cache.
GLIDE_BATCH = 128


class RouteModel(ABC):
    """Speeds a vehicle may have at each station, and the moves between them.

    This part is the same for every vehicle: the road, the grids, tyres and
    brakes. A subclass per kind of drivetrain adds what the engine can do.
    """

    picks_gears = False  # An automatic does, so no plan can order one.

    def __init__(
        self,
        route: Route,
        vehicle: Vehicle,
        settings: Settings,
        curve: TorqueCurve,
        grid_scale: float = 1.0,
        signals: Sequence[RouteEvent] = (),
        corridor: Corridor | None = None,
        ends: Ends = WHOLE_ROUTE,
    ):
        self.route = RouteLookup(route)
        self.ends = ends
        self.vehicle = vehicle
        self.settings = settings
        self.grid_scale = grid_scale
        self.corridor = corridor
        self.curve = curve
        self.engine = EngineModel(vehicle.engine, curve, vehicle.fuel)
        self.crank_inertia = vehicle.engine.crank_inertia_kg_m2
        fuel_l = settings.fuel_in_tank_l(vehicle)
        fuel_mass = (fuel_l or 0) * vehicle.fuel.density_kg_l
        self.initial_fuel = float("inf") if fuel_l is None else fuel_mass
        self.mass = vehicle.mass_kg(fuel_mass, settings.payload_kg)
        # Wheels always turn with the road; the engine's inertia is added
        # through its torque while the clutch is engaged.
        self.inertial_mass = self.mass + vehicle.wheel_mass_kg()
        self.ratios = overall_ratios(vehicle)
        self.gear_count = len(self.ratios)
        self.rpm_factors = rpm_per_mps(vehicle)
        self.wheel_torque_ratios = (
            np.array(self.ratios) / vehicle.chassis.wheel_radius_m
        )
        # Mode 0 is declutched; its placeholder ratio keeps arithmetic finite.
        self.mode_ratio = np.r_[1.0, self.wheel_torque_ratios]
        self.mode_factor = np.r_[0.0, self.rpm_factors]
        self.score = Score(self.route.length, vehicle, settings, curve)
        self._set_gearbox()
        begin, _ = ends
        self.initial_gear = begin.gear if begin else self._starting_gear()

        self.targets = settings.use_speed_targets and self.route.has_speed
        # Optional soft arrival target, in every objective. Arriving later adds a
        # dimensionless penalty of 5 * (lateness / target)^2; it is never a limit.
        self.goal = route.time_goal_s
        self._place_stations(signals)
        self._choose_speeds()
        self._number_nodes()
        start = int(np.argmin(abs(self.speeds - settings.start_speed_mps)))
        self.source = self._node(self.initial_gear, start)
        self.sink = len(self.stations) * self.layer_size
        self.time_limit_s = self._time_limit(signals)
        self.edge_time_limit_s = float("inf") if signals else self.time_limit_s
        self._cut_intervals()
        self.road = self._interval_arrays()
        self.timed_signals = time_lights(
            route,
            self.route,
            self.stations,
            signals,
            vehicle,
            settings,
            self.score,
            self.road["idle_flow"],
        )
        # A light is first seen at a station, never in the middle of a glide.
        self.signal_reveals = {light.base.reveal for light in self.timed_signals}
        self.wave_summaries = [
            (
                wave.name,
                sum(1 for event in signals if event.wave == wave.name),
                wave.speed_mps,
            )
            for wave in route.waves
        ]

    @abstractmethod
    def _set_gearbox(self) -> None:
        """Set ``clutch_torque_limit``, ``launch_rpms`` and whatever else it needs."""

    @abstractmethod
    def _starting_gear(self) -> int:
        """The gear a route begins in."""

    @abstractmethod
    def _number_nodes(self) -> None:
        """Lay out one station: ``physical_nodes``, ``launch_nodes``, ``layer_size``."""

    @abstractmethod
    def _idle_flow(self, density: Numeric) -> Numeric:
        """Fuel flow with the vehicle stopped and the engine running."""

    @abstractmethod
    def _strongest_push(self) -> float:
        """More force than the driveline can ever put on the road, in newtons."""

    @abstractmethod
    def _segment(
        self, interval: Interval, pairs: SpeedPairs, *, starting: bool
    ) -> Edges:
        """Edges of one interval between some pairs of speeds."""

    @abstractmethod
    def _held_edges(self, first: int, last: int, pull: bool) -> list[Edges]:
        """Closed or, with ``pull``, full throttle over several intervals."""

    def _shift_edges(self, first: int, last: int) -> list[Edges]:
        """Gear changes that outlast one interval. None if shifts keep the drive."""
        return []

    @abstractmethod
    def expand(
        self,
        start: int,
        span: int,
        v0: float,
        v1: float,
        previous_gear: int,
        gear: int,
        *,
        pull: bool,
    ) -> Iterable[PlanRow]:
        """Rows of an edge over several intervals, recomputed as in the build."""

    @abstractmethod
    def trace(self, row: PlanRow, duration: float, density: float) -> EngineTrace:
        """The engine over a plan's interval of ``duration`` seconds in motion."""

    def _place_stations(self, signals: Sequence[RouteEvent]) -> None:
        """Where the plan may change its mind: close together where it matters."""
        vehicle, settings = self.vehicle, self.settings
        # Above the highest gear's redline only gravity and wind can push.
        self.powered_limit = vehicle.engine.redline_rpm / self.rpm_factors[-1]
        acceleration = (
            self.curve.max_torque_nm
            * self.ratios[0]
            * vehicle.drivetrain.efficiency
            / (vehicle.chassis.wheel_radius_m * self.inertial_mass)
        )
        width = 2 * self.corridor.margin if self.corridor else self.powered_limit
        speeds = max(1, ceil(width / settings.speed_step_mps))
        self.stations, self.interval_budget, self.minimum_intervals = distance_mesh(
            self.route,
            settings,
            acceleration,
            vehicle.chassis.brake_limit_mps2,
            MAX_TRANSITIONS,
            speeds**2 * self.gear_count * 2,
            self.grid_scale,
            tuple(event.distance_m for event in signals),
        )
        self.signal_stations = {
            bisect_left(self.stations, event.distance_m) for event in signals
        }

    def _coast_limit(self) -> float:
        """The fastest speed that hills and wind can carry the vehicle to."""
        limit = self.powered_limit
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
            limit = max(limit, equilibrium)
        return limit

    def _choose_speeds(self) -> None:
        """The speed grid, and by station which of its speeds the plan may use."""
        settings, step = self.settings, self.settings.speed_step_mps
        _, end = self.ends
        band = (
            self.route.band_at((self.stations[-2] + self.stations[-1]) / 2)
            if self.targets
            else None
        )
        self.finish_min = max(
            band[0] if band and band[0] > 0 else 1.0,
            settings.start_speed_mps if settings.finish == "start_speed" else 0.0,
        )
        extras = [settings.start_speed_mps, STOP_SPEED]
        if band:
            extras.append(band[0])
        if end:
            self.finish_min = end.speed_mps
            extras.append(end.speed_mps)
        powered, coasted = self.powered_limit, self._coast_limit()
        # A launch needs small steps whatever the cruising grid is: its first
        # intervals are too short to gain more.
        launch_step = min(step, REFERENCE_SPEED_STEP)
        regular = np.r_[
            np.arange(0, min(LAUNCH_GRID_SPEED, powered), launch_step),
            np.arange(0, powered, step),
            np.linspace(
                powered, coasted, min(24, ceil((coasted - powered) / step) + 1)
            ),
            extras,
        ]
        self.speeds = regular = np.unique(np.round(regular, 9))
        self.submeter_launch = (
            settings.start_speed_mps == 0
            and settings.step_min_m == 0.5
            and self.stations[:3] == [0, 0.5, 1]
        )
        midpoints = np.empty(0)
        if self.submeter_launch:
            # v² is proportional to distance during constant acceleration.
            # Include intermediate speeds corresponding to the 1 m launch arcs.
            midpoints = regular[(regular > 0) & (regular <= 5)] / sqrt(2)
            midpoints = np.round(midpoints, 9)
            self.speeds = np.union1d(regular, midpoints)
        if self.corridor is None:
            self.allowed = np.ones((len(self.stations), len(self.speeds)), dtype=bool)
        else:
            allowed = self.corridor.allows(self.stations, self.speeds)
            used = allowed.any(axis=0)
            self.speeds, self.allowed = self.speeds[used], allowed[:, used]
        if end:
            self.allowed[-1] = np.isclose(self.speeds, end.speed_mps)
        self.half_launch_speeds = np.isin(self.speeds, midpoints)
        self.regular_speeds = np.isin(self.speeds, regular)
        self.speed_count = len(self.speeds)

    def _time_limit(self, signals: Sequence[RouteEvent]) -> float:
        """Internal safety bound that keeps the graph finite.

        Without a time weight (Economy, no target) the cheapest plan would
        otherwise crawl. The time stopped at events comes on top: no riding can
        shorten it.
        """
        stops = [event for event in self.route.events if event.always_stops]
        return (
            90
            + self.route.length / 2
            + sum(fixed_wait(event, self.settings) for event in stops)
            + sum(
                max(
                    signal_wait(event, self.settings),
                    event.cycle_s or self.settings.traffic_light_cycle_s,
                )
                for event in signals
            )
        )

    def _cut_intervals(self) -> None:
        """The road between every two stations, as the moves see it."""
        settings = self.settings
        events_at = {event.distance_m: event for event in self.route.events}
        stops_at = sorted(
            event.distance_m for event in self.route.events if event.always_stops
        )
        if settings.finish == "stop":
            stops_at.append(self.route.length)
        self.intervals: list[Interval] = []
        # The fixed stops, by the station where the vehicle waits.
        self.waits: dict[int, Wait] = {}
        self.wet_road: list[bool] = []
        for index, (left, right) in enumerate(zip(self.stations, self.stations[1:])):
            road = self.interval_road(left, right)
            midpoint = (left + right) / 2
            age = self.route.rain_age_at(midpoint)
            wetness = (
                0.0 if age is None else max(0.0, 1 - age / settings.drying_time_hours)
            )
            self.wet_road.append(wetness > 0)
            band = road.band if self.targets else None
            next_stop = bisect_right(stops_at, midpoint)
            if band and next_stop < len(stops_at):
                # Nobody is late for a speed target while braking for a stop.
                remaining = stops_at[next_stop] - midpoint
                deceleration = (
                    self.score.brake_threshold * self.vehicle.chassis.brake_limit_mps2
                )
                approach_speed = sqrt(STOP_SPEED**2 + 2 * deceleration * remaining)
                minimum, target, maximum = band
                band = (
                    min(minimum, approach_speed),
                    None if target is None else min(target, approach_speed),
                    maximum,
                )
            loads = road_loads(road, self.vehicle, 0, self.mass)
            burn = 1.0
            if settings.cold_start_m is not None:
                driven = settings.cold_start_m + midpoint
                burn += cold_engine_excess(
                    self.vehicle.engine.cold_start, driven, road.temperature_k
                )
            arrival, departure = events_at.get(right), events_at.get(left)
            wait = None
            if departure is not None and departure.always_stops:
                wait = self._stop_fuel(
                    fixed_wait(departure, settings), loads.density, burn
                )
                self.waits[index] = wait
            self.intervals.append(
                Interval(
                    length_m=right - left,
                    loads=loads,
                    headwind_mps=road.headwind_mps,
                    band=band,
                    ends_route=index + 2 == len(self.stations),
                    stops=arrival is not None and arrival.always_stops,
                    wait=wait,
                    curvature_per_m=road.curvature_per_m,
                    grip_scale=1 - (1 - settings.wet_grip_multiplier) * wetness,
                    burn=burn,
                )
            )

    def _interval_arrays(self) -> dict[str, np.ndarray]:
        """The intervals again, one array per property."""
        chassis, cuts = self.vehicle.chassis, self.intervals
        loads = [cut.loads for cut in cuts]
        density = np.array([load.density for load in loads])
        normal = np.array([load.normal_n for load in loads])
        grip_scale = np.array([cut.grip_scale for cut in cuts])
        grip = chassis.grip_coefficient * normal * grip_scale
        burn = np.array([cut.burn for cut in cuts])
        # A missing average is NaN in the arrays; the tracking cost skips it.
        lower, target, upper = np.array(
            [cut.band or (0.0, 0.0, 0.0) for cut in cuts], dtype=float
        ).T
        return {
            "length": np.array([cut.length_m for cut in cuts]),
            "headwind": np.array([cut.headwind_mps for cut in cuts]),
            "density": density,
            "resist": np.array([load.grade_n + load.rolling_n for load in loads]),
            "grade": np.array([load.grade_n for load in loads]),
            "drag": 0.5 * density * chassis.drag_area_m2,
            "brake_capacity": np.minimum(grip, chassis.brake_limit_mps2 * self.mass),
            "ends": np.array([cut.ends_route or cut.stops for cut in cuts]),
            "stops": np.array([cut.stops for cut in cuts]),
            "banded": np.array([cut.band is not None for cut in cuts]),
            "normal": normal,
            "curvature": np.array([cut.curvature_per_m for cut in cuts]),
            "grip_scale": grip_scale,
            "burn": burn,
            "grip": grip,
            "lower": lower,
            "target": target,
            "upper": upper,
            "idle_flow": self._idle_flow(density) * burn,
        }

    def time_penalty(self) -> tuple[np.ndarray, np.ndarray] | None:
        """Slopes and offsets of lines under the squared lateness cost."""
        if self.goal is None:
            return None
        ratios = np.r_[
            0, np.geomspace(0.01, max(0.011, self.time_limit_s / self.goal), 36)
        ]
        slopes = 10 * ratios / self.goal
        return slopes, -5 * ratios**2 - slopes * self.goal

    def _stop_fuel(self, seconds: float, density: float, burn: float) -> Wait:
        start_stop = self.vehicle.start_stop
        off = start_stop.enabled and seconds >= start_stop.minimum_stop_s
        burning = start_stop.restart_fuel_idle_s if off else seconds
        flow = float(self._idle_flow(density)) * burn
        return Wait(seconds, flow * burning, off)

    def corner_load(
        self, v0: Numeric, v1: Numeric, curvature: Numeric, grip: Numeric
    ) -> tuple[Numeric, Numeric]:
        lateral_acceleration = np.maximum(v0, v1) ** 2 * curvature
        return lateral_acceleration, self.mass * lateral_acceleration / grip

    def _corner_force_limit(
        self, grip_fraction: Numeric, curvature: Numeric, grip: Numeric
    ) -> Numeric:
        remaining = CORNER_GRIP_LIMIT**2 - grip_fraction**2
        capacity = np.where(
            remaining >= 0, grip * np.sqrt(np.maximum(0, remaining)), -1
        )
        return np.where(curvature > 0, capacity, np.inf)

    def _road_arrays(self, index: int | np.ndarray) -> dict[str, Any]:
        """Per-interval road terms for interval indices, broadcast-ready."""
        index = np.asarray(index)
        return {key: values[index] for key, values in self.road.items()}

    def _drag(self, rpm: Numeric) -> Numeric:
        return gearbox_drag(self.vehicle.drivetrain, rpm)

    def _governor(self, rpm: Numeric) -> Numeric:
        """Share of the full torque the rev limiter lets through."""
        engine = self.vehicle.engine
        return np.clip((engine.redline_rpm - rpm) / engine.limiter_range_rpm, 0, 1)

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
        last = len(self.intervals) if last is None else last
        stage = StageProgress(progress, "glides", last - first)
        blocks = []
        for start in range(first, last, GLIDE_BATCH):
            stage.advance(start - first)
            end = min(last, start + GLIDE_BATCH)
            blocks += self._held_edges(start, end, False)
            blocks += self._held_edges(start, end, True)
            blocks += self._shift_edges(start, end)
        stage.finish()
        if not blocks:
            return None
        glides = join_edges(blocks)
        order = np.argsort(glides.tails // self.layer_size, kind="stable")
        return glides.take(order)

    def _node(self, mode: int | np.ndarray, speed_index: int | np.ndarray) -> Any:
        """A positive gear is coupled and a negative gear is declutched."""
        state = np.abs(mode) - 1 + (mode < 0) * self.gear_count
        return state * self.speed_count + speed_index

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

    def _moves(self, interval: Interval, pairs: SpeedPairs) -> Moves:
        """The speed changes the road and tyres allow, whatever drives them."""
        v0, v1, rows, cols = pairs
        loads = interval.loads
        mean_speed = (v0 + v1) / 2
        vehicle = self.vehicle
        grip = vehicle.chassis.grip_coefficient * loads.normal_n * interval.grip_scale
        brake_capacity = min(grip, vehicle.chassis.brake_limit_mps2 * self.mass)
        air_speed = mean_speed + interval.headwind_mps
        aero_force = (
            0.5
            * loads.density
            * vehicle.chassis.drag_area_m2
            * air_speed
            * abs(air_speed)
        )
        acceleration = (v1**2 - v0**2) / (2 * interval.length_m)
        force = (
            self.inertial_mass * acceleration
            + loads.grade_n
            + loads.rolling_n
            + aero_force
        )
        traction, front = drive_limits(
            vehicle.chassis, loads.normal_n, loads.grade_n, self.mass, acceleration
        )
        traction *= interval.grip_scale
        duration = np.divide(
            interval.length_m,
            mean_speed,
            out=np.zeros_like(mean_speed),
            where=mean_speed > 0,
        )
        allowed = (
            (duration > 0)
            & (
                duration + (interval.wait.seconds if interval.wait else 0)
                <= self.edge_time_limit_s
            )
            & (force >= -brake_capacity)
        )
        if interval.stops:
            allowed &= v1 == STOP_SPEED
        if interval.ends_route and self.settings.finish == "stop":
            allowed &= v1 == STOP_SPEED
        elif interval.ends_route:
            allowed &= v1 >= self.finish_min - 1e-8
        else:
            allowed &= v1 > 0
        # Drop the pairs no gear can drive before the work per gear.
        strongest = np.minimum(traction, self._strongest_push())
        k = np.flatnonzero(allowed & (force <= strongest + 1e-6))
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
        tracking = self.score.tracking_cost(v0, v1, duration, interval.band)
        base_cost = self.score.time_cost(duration, tracking)
        capacity = np.full(len(v0), np.inf)
        if interval.curvature_per_m:
            _, fraction = self.corner_load(v0, v1, interval.curvature_per_m, grip)
            capacity = self._corner_force_limit(
                fraction, interval.curvature_per_m, grip
            )
            allowed &= abs(force) <= capacity
            traction = np.minimum(traction, capacity)
            base_cost += self.score.corner_cost(fraction, duration)
        return Moves(
            v0,
            v1,
            rows,
            cols,
            acceleration,
            force,
            traction,
            front,
            duration,
            allowed,
            base_cost,
            brake_capacity,
            capacity,
        )

    def _after_wait(self, edges: Edges, wait: Wait | None) -> Edges:
        """Edges that leave a stop, with the time and fuel of the wait."""
        if not wait:
            return edges
        return replace(
            edges,
            costs=edges.costs
            + self.score.time_cost(wait.seconds)
            + self.score.fuel_cost(wait.fuel_kg),
            time_s=edges.time_s + wait.seconds,
            fuel_kg=edges.fuel_kg + wait.fuel_kg,
        )

    def _grid_segment(
        self, interval: Interval, starts: bytes, ends: bytes, starting: bool
    ) -> Edges:
        """Edges of one interval between the grid speeds its ends allow.

        ``starts`` and ``ends`` hold a row of ``allowed`` each, as cache keys.
        """
        rows, cols = (
            np.flatnonzero(np.frombuffer(row, dtype=bool)) for row in (starts, ends)
        )
        rows, cols = np.repeat(rows, len(cols)), np.tile(cols, len(rows))
        pairs = self.speeds[rows], self.speeds[cols], rows, cols
        return self._segment(interval, pairs, starting=starting)

    def build(self, progress: ProgressCallback | None = None) -> Edges | None:
        """Every move from the start to the finish, or None if no plan gets there."""
        size, count = self.layer_size, len(self.intervals)
        blocks: list[Edges] = []
        transition_count = 0
        reachable = np.zeros((count + 1, size), dtype=bool)
        reachable[0, self.source] = True
        # Steady stretches repeat the same interval.
        shared_segment = lru_cache(maxsize=12)(self._grid_segment)
        # The size projection needs only the glides that start in its first
        # intervals. The rest, the slow part, waits until it has passed, so an
        # oversized grid fails in seconds instead of after every glide.
        projected = min(count, max(20, count // 20))
        glides = self.all_glides(0, projected)
        graph = StageProgress(progress, "graph", count)
        for index in range(count):
            if index >= projected:
                self._check_size(transition_count / index * count)
                if index == projected:
                    glides = self.all_glides(projected, progress=progress)
                graph.advance(index)
            if not reachable[index].any():
                continue
            nodes = np.flatnonzero(reachable[index, : self.physical_nodes])
            for tails, heads in self._state_changes(index, nodes):
                reachable[index, heads] = True
                transition_count += len(tails)
                blocks.append(free_edges(tails + index * size, heads + index * size))
            for block in self._edges_from(index, glides, shared_segment):
                active = reachable[index][block.tails - index * size]
                if self.submeter_launch:
                    active &= self._fits_launch(index, block)
                if not active.any():
                    continue
                kept = block.take(active)
                transition_count += len(kept.tails)
                self._check_size(transition_count)
                layers, local = np.divmod(kept.heads, size)
                reachable[layers, local] = True
                blocks.append(kept)
        graph.finish()
        arrivals = reachable[count]
        if not arrivals.any():
            last = int(np.flatnonzero(reachable.any(axis=1))[-1])
            self.unreachable_reason = self.describe_gap(last)
            return None
        _, end = self.ends
        if end and not self.picks_gears:
            wanted = self._node(end.gear, 0) // self.speed_count
            arrivals &= np.arange(size) // self.speed_count == wanted
            if not arrivals.any():
                self.unreachable_reason = self.describe_gap(count - 1)
                return None
        terminal = np.flatnonzero(arrivals) + count * size
        blocks.append(free_edges(terminal, np.full(len(terminal), self.sink), span=1))
        return join_edges(blocks)

    def _state_changes(
        self, index: int, nodes: np.ndarray
    ) -> Iterator[tuple[np.ndarray, np.ndarray]]:
        """Nodes of one station that lead to others there, taking no time."""
        return iter(())

    def _edges_from(
        self, index: int, glides: Edges | None, shared_segment: Callable[..., Edges]
    ) -> Iterator[Edges]:
        """Edges that start at one station: over one interval, then over several."""
        size = self.layer_size
        block = shared_segment(
            self.intervals[index],
            self.allowed[index].tobytes(),
            self.allowed[index + 1].tobytes(),
            index == 0 and self.settings.start_speed_mps == 0,
        )
        yield replace(
            block,
            tails=block.tails + index * size,
            heads=block.heads + (index + 1) * size,
        )
        if glides is not None:
            # Glides come in order of their first station.
            bounds = np.array([index, index + 1], dtype=glides.tails.dtype) * size
            yield glides.take(slice(*np.searchsorted(glides.tails, bounds)))

    def _fits_launch(self, index: int, block: Edges) -> np.ndarray:
        """Which edges keep one acceleration over the first two half metres.

        Splitting them only serves the integration. Once one metre has elapsed,
        each station can choose anew.
        """
        landing = block.heads % self.speed_count
        if index == 0:
            return (block.span == 1) & self.half_launch_speeds[landing]
        fits = self.regular_speeds[landing]
        if index == 1:
            speed_in = self.speeds[block.tails % self.speed_count]
            steady = abs(self.speeds[landing] ** 2 - 2 * speed_in**2) < 1e-7
            fits = fits & (block.span == 1) & steady
        return fits

    @staticmethod
    def _check_size(transitions: float) -> None:
        if transitions > MAX_TRANSITIONS:
            raise GridTooLarge(
                "The optimization grid is too large. Increase the distance or speed step, or shorten the route."
            )

    def describe_gap(self, index: int) -> str:
        left, right = self.stations[index : index + 2]
        road = self.interval_road(left, right)
        nearby = [
            f"{event.kind.replace('_', ' ')} at {event.distance_m:.2f} m"
            for event in self.route.events
            if left - 25 <= event.distance_m <= right + 25
        ]
        if self.intervals[index].stops or (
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
