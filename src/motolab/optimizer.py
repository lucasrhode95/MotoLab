"""Route-wide optimal control delegated to compiled graph and MIP solvers."""

from base64 import b64decode, b64encode
from bisect import bisect_left, bisect_right
from collections import Counter
from copy import copy
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
from gzip import compress, decompress
from json import dumps, loads
from math import ceil, sqrt

import numpy as np

from .cycle_policy import CyclePolicy, TimedSignal, choose_cycles
from .domain import RPM_TO_RAD_S, Route, RouteLookup, Settings, Vehicle
from .mesh import distance_mesh, grid_point, grid_route
from .physics import (
    EngineModel,
    G,
    TorqueCurve,
    clamp,
    drive_limits,
    estimate_curve,
    overall_ratios,
    road_loads,
    rpm_per_mps,
)
from .progress import StageProgress
from .signal_cycle import Cycle, amber_seconds
from .signal_policy import Signal, SignalPolicy, price_policy
from .solver_adapter import PathProblem, solve_path
from .speed_lp import refine

MODEL_VERSION = "spatial-physics-v8"
OPTIMIZER_VERSION = "spatial-path-v15"
SHIFT_COST_S = 0.25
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
MAX_TRANSITIONS = 8_000_000
MAX_SPEED_STEP = 2.0  # m/s. Coarsest grid tried automatically for long routes.
# Longest unpowered glide edge, in control intervals. Natural deceleration is
# exact inside a glide, so speed-grid rounding happens once per glide.
GLIDE_SEGMENTS = 12


def signal_probability(event, settings):
    if event.probability_closed is not None:
        return event.probability_closed
    return 1 - (event.green_share or settings.traffic_light_green_share)


def signal_wait(event, settings):
    if event.wait_s is not None:
        return event.wait_s
    if event.cycle_s is not None:
        share = event.green_share or settings.traffic_light_green_share
        return event.cycle_s * (1 - share) / 2
    return settings.traffic_light_wait_s


def light_phases(event, settings, limit_mps):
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


def validate_first_stop(route, vehicle, settings):
    """Reject a rolling start that cannot reach its first required stop."""
    speed = settings.start_speed_mps
    if speed <= STOP_SPEED:
        return
    stops = [
        event.distance_m
        for event in route.events
        if event.kind == "stop_sign"
        or event.kind == "traffic_light"
        and (
            event.mode == "closed"
            or event.mode != "open"
            and signal_probability(event, settings) > 0
        )
    ]
    if settings.finish == "stop":
        stops.append(route.length_m)
    if not stops:
        return
    chassis, drivetrain = vehicle.chassis, vehicle.drivetrain
    lookup = RouteLookup(route)
    fuel = (settings.fuel_in_tank_l(vehicle) or 0) * vehicle.fuel.density_kg_l
    mass = vehicle.mass_kg(fuel, settings.payload_kg)
    # Upper bounds on braking help from grade, tire rolling loss, drag and
    # engine braking. If these cannot stop in time, the real limits cannot.
    road = lookup.series
    density = 125_000 / (287.05 * min(road["temperature_k"].y))
    air = max(0.0, speed + max(road["headwind_mps"].y))
    engine_force = (
        drivetrain.clutch_capacity_nm
        * overall_ratios(vehicle)[0]
        / (chassis.wheel_radius_m * drivetrain.efficiency)
    )
    drag_force = 0.5 * density * chassis.drag_area_m2 * air**2
    max_deceleration = (
        chassis.brake_limit_mps2
        + G * (1 + chassis.rolling_coefficient)
        + (drag_force + engine_force) / mass
    )
    earliest = (speed**2 - STOP_SPEED**2) / (2 * max_deceleration)
    if min(stops) + 1e-8 < earliest:
        raise ValueError(
            f"The stop at {min(stops):.2f} m is too close for a starting speed of "
            f"{speed * 3.6:g} km/h. Lower the starting speed or move the stop."
        )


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


@dataclass(frozen=True, slots=True)
class ShiftPhase:
    cost: float
    click_at_s: float | None = None
    sync_s: float = 0.0
    heat_j: float = 0.0
    locks_at_end: bool = False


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


def join_edges(blocks):
    return Edges(
        *[
            np.concatenate([getattr(block, name) for block in blocks]).astype(
                kind, copy=False
            )
            for name, kind in EDGE_TYPES.items()
        ]
    )


def positive_moments(a, b):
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

    def add(self, band, start_speed, end_speed, dt):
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
        signals=(),
    ):
        route = grid_route(route, settings.step_min_m)
        signals = tuple(
            event.model_copy(
                update={
                    "distance_m": grid_point(
                        event.distance_m, settings.step_min_m, route.length_m
                    )
                }
            )
            for event in signals
        )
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
        # Internal safety bound that keeps the graph finite. Without a time
        # weight (Economy, no target) the cheapest plan would otherwise crawl.
        self.time_limit_s = min(28800, 90 + self.route.length / 2)
        self.edge_time_limit_s = float("inf") if signals else self.time_limit_s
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
        rated_rpm = max(curve.points, key=lambda p: p.torque_nm * p.rpm).rpm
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
            max(1, ceil(powered_limit / settings.speed_step_mps)) ** 2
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
        powered_speeds = np.arange(0, powered_limit, speed_step)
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
            self.half_launch_speeds = np.isin(self.speeds, midpoints)
        else:
            self.speeds = regular_speeds
        self.regular_speeds = np.isin(self.speeds, regular_speeds)
        self.speed_count = len(self.speeds)
        self.gear_count = len(self.ratios)
        self.physical_nodes = 2 * self.gear_count * self.speed_count
        self.launch_nodes = self.physical_nodes + self.gear_count * self.speed_count
        self.layer_size = self.launch_nodes + len(self.launch_rpms) * self.speed_count
        start_speed_index = int(
            np.argmin(abs(self.speeds - self.settings.start_speed_mps))
        )
        self.source = self.node(self.initial_gear, start_speed_index)
        self.sink = len(self.stations) * self.layer_size
        self.v0, self.v1 = np.broadcast_arrays(
            self.speeds[:, None], self.speeds[None, :]
        )
        self.mean_speed = (self.v0 + self.v1) / 2
        self.wheel_torque_ratios = (
            np.array(self.ratios) / self.vehicle.chassis.wheel_radius_m
        )
        self.segments = []
        events_at = {float(event.distance_m): event for event in self.route.events}
        known_stops = sorted(
            event.distance_m
            for event in self.route.events
            if event.kind == "stop_sign"
            or (event.kind == "traffic_light" and event.mode == "closed")
        )
        if self.settings.finish == "stop":
            known_stops.append(self.route.length)
        self.stop_at = []
        self.wait_at = []
        self.wait_fuel_at = []
        self.wait_engine_off = []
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
            event = events_at.get(float(right))
            stops = bool(
                event
                and (
                    event.kind == "stop_sign"
                    or event.kind == "traffic_light"
                    and (event.mode or "probabilistic") == "closed"
                )
            )
            departure_event = events_at.get(float(left))
            wait_s = 0.0
            if departure_event and departure_event.kind == "stop_sign":
                wait_s = (
                    self.settings.stop_sign_wait_s
                    if departure_event.wait_s is None
                    else departure_event.wait_s
                )
            elif (
                departure_event
                and departure_event.kind == "traffic_light"
                and (departure_event.mode or "probabilistic") == "closed"
            ):
                wait_s = signal_wait(departure_event, self.settings)
            loads = road_loads(road, self.vehicle, 0, self.mass)
            wait_fuel, off = self.stop_fuel(wait_s, loads.density)
            self.stop_at.append(stops)
            self.wait_at.append(wait_s)
            self.wait_fuel_at.append(wait_fuel)
            self.wait_engine_off.append(off)
            self.segments.append(
                (
                    right - left,
                    loads,
                    road.headwind_mps,
                    band,
                    index + 2 == len(self.stations),
                    stops,
                    wait_s,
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
            "ends": np.array(
                [seg[4] or self.stop_at[i] for i, seg in enumerate(self.segments)]
            ),
            "stops": np.array(self.stop_at),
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
        self.signals = []
        timed = []
        for event, station, reveal in zip(
            signals, signal_stations, reveal_distances, strict=True
        ):
            timing = wave_heads.get(event.wave, event)
            wait = signal_wait(timing, self.settings)
            fuel, off = self.stop_fuel(wait, self.road["density"][station])
            self.signals.append(
                Signal(
                    bisect_left(self.stations, reveal),
                    station,
                    signal_probability(timing, settings),
                    wait,
                    fuel,
                    self.time_weight * wait / self.time_scale
                    + self.fuel_weight * fuel / self.fuel_scale,
                    off,
                )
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
                    self.signals[-1],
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
        self.cycle_reveals = (
            {light.base.reveal for light in self.timed_signals}
            if any(light.cycle for light in self.timed_signals)
            else set()
        )
        # Mode 0 is declutched; its placeholder ratio keeps arithmetic finite.
        self.mode_ratio = np.r_[1.0, self.wheel_torque_ratios]
        self.mode_factor = np.r_[0.0, self.rpm_factors]

    def stop_fuel(self, seconds, density):
        if not seconds:
            return 0.0, False
        start_stop = self.vehicle.start_stop
        off = start_stop.enabled and seconds >= start_stop.minimum_stop_s
        idle_seconds = start_stop.restart_fuel_idle_s if off else seconds
        return float(self.engine.idle_fuel(density)) * idle_seconds, off

    def brake_cost(self, force, capacity, duration):
        excess = np.maximum(0.0, force / capacity - self.brake_threshold)
        return BRAKE_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def rev_cost(self, rpm0, rpm1, duration):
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

    def lug_cost(self, rpm, load, duration):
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

    def tip_in(self, rpm, load, flow, engaged):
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

    def corner_load(self, v0, v1, curvature, grip):
        lateral_acceleration = np.maximum(v0, v1) ** 2 * curvature
        return lateral_acceleration, self.mass * lateral_acceleration / grip

    def corner_cost(self, grip_fraction, duration):
        excess = np.maximum(0.0, grip_fraction - self.corner_threshold)
        return CORNER_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def corner_force_limit(self, grip_fraction, curvature, grip):
        remaining = CORNER_GRIP_LIMIT**2 - grip_fraction**2
        capacity = np.where(
            remaining >= 0, grip * np.sqrt(np.maximum(0, remaining)), -1
        )
        return np.where(curvature > 0, capacity, np.inf)

    def tracking_cost(self, v0, v1, duration, band):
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
        below, below_sq = positive_moments(lower - v0, lower - v1)
        above, above_sq = positive_moments(v0 - upper, v1 - upper)
        tolerance = target * self.settings.reference_deadband
        slow = np.where(has_target, target - tolerance, lower)
        fast = np.where(has_target, target + tolerance, upper)
        _, slow_sq = positive_moments(slow - v0, slow - v1)
        _, fast_sq = positive_moments(v0 - fast, v1 - fast)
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

    def road_arrays(self, index):
        """Per-interval road terms for interval indices, broadcast-ready."""
        index = np.asarray(index)
        return {key: values[index] for key, values in self.road.items()}

    def unpowered(self, index, v0, v1, mode, *, closed, brake_only=False):
        """Terms of intervals ridden declutched (mode 0) or in gear ``mode``.

        Arguments broadcast. In gear, ``closed`` holds the throttle closed;
        otherwise the engine supplies any positive demand. Brakes cover the
        remaining force, so a negative brake marks an infeasible pair.
        """
        vehicle = self.vehicle
        road = self.road_arrays(index)
        mean = (v0 + v1) / 2
        acceleration = (v1**2 - v0**2) / (2 * road["length"])
        air = mean + road["headwind"]
        force = (
            self.inertial_mass * acceleration
            + road["resist"]
            + road["drag"] * air * abs(air)
        )
        duration = road["length"] / np.maximum(mean, 1e-9)
        mode = np.asarray(mode)
        efficiency = vehicle.drivetrain.efficiency
        ratio = self.mode_ratio[mode]
        rpm = mean * self.mode_factor[mode]
        crank = self.crank_inertia * ratio * acceleration
        demand = (
            np.full(np.broadcast(force, rpm).shape, -1e9)
            if closed
            else force / ratio * np.where(force >= 0, 1 / efficiency, efficiency)
            + crank
        )
        operation = self.engine.operate(
            np.maximum(rpm, 1.0), demand, road["density"], shaft_only=brake_only
        )
        shaft = operation if brake_only else operation[0]
        wheel = shaft - crank
        engaged = mode > 0
        drive = np.where(
            engaged, wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency), 0
        )
        brake = drive - force
        if brake_only:
            return brake
        _, load, flow = operation
        fuel = np.where(engaged, flow, road["idle_flow"]) * duration
        load = np.where(engaged, load, 0.0)
        band = (road["lower"], road["target"], road["upper"])
        tracking = np.where(
            road["banded"], self.tracking_cost(v0, v1, duration, band), 0.0
        )
        cost = (
            tracking + self.time_weight * duration
        ) / self.time_scale + self.fuel_weight * fuel / self.fuel_scale
        cost += self.brake_cost(brake, road["brake_capacity"], duration)
        factor = self.mode_factor[mode]
        cost += self.rev_cost(v0 * factor, v1 * factor, duration)
        cost += np.where(engaged, self.lug_cost(rpm, load, duration), 0.0)
        if np.any(road["curvature"]):
            _, fraction = self.corner_load(v0, v1, road["curvature"], road["grip"])
            cost += self.corner_cost(fraction, duration)
        return duration, fuel, load, brake, drive, cost

    def glide_drive_allowed(self, index, v0, v1, mode, drive, brake):
        road = self.road_arrays(index)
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
            capacity = self.corner_force_limit(
                fraction, road["curvature"], road["grip"]
            )
            allowed &= abs(drive - brake) <= capacity
        return allowed

    def natural(self, index, v0, mode):
        """End speed of unbraked declutched or closed-throttle intervals.

        Declutched, the mean-speed force balance is a quadratic in the end
        speed. In gear, Newton steps start from that solution. The result is
        nudged down so any residual becomes a small brake force, keeping the
        interval physically valid and its energy balance exact.
        """
        road = self.road_arrays(index)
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
                brake = self.unpowered(
                    index, v0, speed, mode, closed=True, brake_only=True
                )
                ahead = self.unpowered(
                    index, v0, speed + step, mode, closed=True, brake_only=True
                )
                slope = (ahead - brake) / step
                change = np.divide(
                    brake, slope, out=np.zeros_like(brake), where=slope < 0
                )
                speed = np.maximum(0.0, speed - np.where(engaged, change, 0))
            brake = self.unpowered(index, v0, speed, mode, closed=True, brake_only=True)
            converged = abs(brake) <= 1e-6 * self.inertial_mass * 9.80665
            result = np.where(engaged, np.where(converged, speed, np.nan), result)
        return np.where(result > 1e-6, result - 1e-7, np.nan)

    def all_glides(self, first=0, last=None, progress=None):
        """Unpowered edges spanning 2 to ``GLIDE_SEGMENTS`` intervals.

        Speed follows the exact natural deceleration and is rounded to the
        grid only in the final interval, by braking or, in gear, by a small
        throttle opening. Glides starting at stations ``first`` to ``last``
        (exclusive, default the end) and every gear are evaluated together.
        """
        engine = self.vehicle.engine
        count, size = len(self.segments), self.layer_size
        last = count if last is None else last
        spans = max(1, min(GLIDE_SEGMENTS, count))
        stage = StageProgress(progress, "glides", spans)

        def rpm_ok(speed, mode):
            rpm = speed * self.mode_factor[mode]
            return (mode == 0) | (
                (rpm >= engine.idle_rpm) & (rpm <= engine.redline_rpm)
            )

        grid = self.speeds[None, :]
        gears = np.arange(self.gear_count + 1)[:, None]
        initial_mode, initial_column = np.nonzero((grid >= 1) & rpm_ok(grid, gears))
        start = np.repeat(np.arange(first, last), len(initial_mode))
        mode = np.tile(initial_mode, last - first)
        column = np.tile(initial_column, last - first)
        speed = self.speeds[column]
        totals = np.zeros((3, len(start)))  # time, fuel, cost
        possible_stop = np.zeros(count + 1, dtype=bool)
        possible_stop[list(self.signal_stations)] = True
        control_boundary = possible_stop.copy()
        control_boundary[list(self.cycle_reveals)] = True
        blocks = []
        for k in range(min(GLIDE_SEGMENTS, count)):
            if not len(start):
                break
            stage.advance(k)
            index = start + k
            natural = self.natural(index, speed, mode)
            if k:
                below = np.searchsorted(self.speeds, np.nan_to_num(natural) + 1e-9) - 1
                road = self.road_arrays(index)
                for raised, target in enumerate((below, below + 1)):
                    target = np.clip(target, 0, self.speed_count - 1)
                    landing = self.speeds[target]
                    duration, fuel, _, brake, drive, cost = self.unpowered(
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
                        & rpm_ok(landing, mode)
                        & (brake >= -1e-7)
                        & (brake <= road["brake_capacity"] + 1e-9)
                        & (totals[0] + duration <= self.edge_time_limit_s)
                        & self.glide_drive_allowed(
                            index, speed, landing, mode, drive, brake
                        )
                    )
                    if raised:
                        # Only an engine can lift the end speed.
                        valid &= (mode > 0) & (below + 1 < self.speed_count)
                    for gear in range(1, self.gear_count + 1):
                        for source, head_mode in ((0, -gear), (gear, gear)):
                            chosen = valid & (mode == source)
                            if not chosen.any():
                                continue
                            local = (
                                self.coast_node(gear, column[chosen])
                                if source == 0
                                else self.node(gear, column[chosen])
                            )
                            zeros = np.zeros(int(chosen.sum()))
                            blocks.append(
                                Edges(
                                    local + start[chosen] * size,
                                    self.node(head_mode, target[chosen])
                                    + (index[chosen] + 1) * size,
                                    (totals[2] + cost)[chosen],
                                    (totals[0] + duration)[chosen],
                                    (totals[1] + fuel)[chosen],
                                    zeros,
                                    zeros,
                                    zeros,
                                    np.full(len(zeros), k + 1),
                                )
                            )
                    coast = valid & (mode == 0) & (self.road["length"][start] <= 12)
                    if coast.any():
                        blocks.extend(
                            self.spanning_shifts(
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
            duration, fuel, _, brake, drive, cost = self.unpowered(
                index, speed, natural, mode, closed=True
            )
            keep = self.glide_drive_allowed(index, speed, natural, mode, drive, brake)
            start, mode, column = start[keep], mode[keep], column[keep]
            totals = (totals + np.array([duration, fuel, cost]))[:, keep]
            speed = natural[keep]
            stage.advance(k + 1)
        stage.finish()
        if not blocks:
            return None
        glides = join_edges(blocks)
        order = np.argsort(glides.tails // size, kind="stable")
        return Edges(*(getattr(glides, name)[order] for name in EDGE_TYPES))

    def spanning_shifts(
        self, start, column, landing, cost, elapsed, fuel, last_time, brake, span
    ):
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
                    self.coast_node(prior, column[keep])
                    + start[keep] * self.layer_size,
                    self.node(gear, landing[keep])
                    + (start[keep] + span) * self.layer_size,
                    score,
                    elapsed[keep],
                    fuel[keep],
                    zeros,
                    zeros,
                    zeros,
                    np.full(len(zeros), -span),
                )

    def expand_shift(self, start, span, v0, v1, source_mode, gear, cost):
        rows = self.expand_glide(start, span, v0, v1, -gear)
        _, work, heat, sync = map(float, self.engagement(gear, v1, None))
        selected = self.selected_gear(source_mode)
        click = self.vehicle.drivetrain.click_time_s if selected != gear else None
        duration = sum(row[3] for row in rows)
        elapsed = 0.0
        for offset, (index, a, b, seconds, fuel, load, brake, drive) in enumerate(rows):
            final = index == start + span - 1
            clicking = click is not None and elapsed < click <= elapsed + seconds
            next_gear = gear if clicking else selected
            # Store the validated model force and split the synchronization time
            # across the phases traversed by the graph edge.
            if final:
                drive = -work / self.road["length"][index]
                brake = max(0, brake + drive)
            sync_duration = max(
                0, min(elapsed + seconds, duration) - max(elapsed, duration - sync)
            )
            phase = ShiftPhase(
                cost if final else 0,
                click - elapsed if clicking else None,
                sync_duration,
                heat if final else 0,
                final,
            )
            yield (
                index,
                a,
                b,
                source_mode if offset == 0 else -selected,
                gear if final else -next_gear,
                seconds,
                fuel,
                load,
                brake,
                drive,
                phase,
            )
            elapsed += seconds
            selected = next_gear

    def expand_glide(self, start, span, v0, v1, gear):
        """Per-interval rows of a glide edge, recomputed as during the build."""
        rows, speed = [], np.array([v0])
        mode = max(0, gear)
        for k in range(span):
            index = start + k
            end = np.array([v1]) if k == span - 1 else self.natural(index, speed, mode)
            duration, fuel, load, brake, drive, _ = self.unpowered(
                index, speed, end, mode, closed=k < span - 1
            )
            rows.append(
                (
                    index,
                    float(speed[0]),
                    float(end[0]),
                    float(duration[0]),
                    float(fuel[0]),
                    float(load[0]),
                    max(0.0, float(brake[0])),
                    float(drive[0]),
                )
            )
            speed = end
        return rows

    def node(self, mode, speed_index):
        """A positive gear is coupled and a negative gear is declutched."""
        state = np.abs(mode) - 1 + (mode < 0) * self.gear_count
        return state * self.speed_count + speed_index

    def coast_node(self, gear, speed_index):
        """Both clutch states can enter the same unpowered transition."""
        return self.physical_nodes + self.node(gear, speed_index)

    def launch_node(self, option, speed_index):
        return self.launch_nodes + option * self.speed_count + speed_index

    def launch_option(self, mode):
        return mode - self.gear_count - 1 if mode > self.gear_count else None

    def selected_gear(self, mode):
        return 1 if mode > self.gear_count else abs(mode)

    def decode(self, node):
        """Return speed and the signed gear mode."""
        state, speed_index = divmod(int(node) % self.layer_size, self.speed_count)
        if state >= 3 * self.gear_count:
            gear = state - 2 * self.gear_count + 1
        else:
            gear = (
                state + 1 if state < self.gear_count else -(state - self.gear_count + 1)
            )
        return float(self.speeds[speed_index]), gear

    def engagement(self, gear, v0, prior):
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

    def spin_up(self, rpm, density):
        idle = self.vehicle.engine.idle_rpm
        midpoint = (idle + rpm) / 2
        torque = float(self.engine.limits(midpoint, density)[1])
        time = self.crank_inertia * (rpm - idle) * RPM_TO_RAD_S / max(torque, 1e-9)
        return time, time * float(self.engine.operate(midpoint, torque, density)[2])

    def launch_edges(
        self,
        v0,
        v1,
        acceleration,
        force,
        duration,
        allowed,
        traction,
        front,
        density,
        band,
        starting,
    ):
        """Hold the selected launch RPM until wheel and crank speeds match."""
        ratio = self.wheel_torque_ratios[0]
        factor = self.rpm_factors[0]
        efficiency = self.vehicle.drivetrain.efficiency
        engine = self.vehicle.engine
        demand = force / (ratio * efficiency)
        locked_demand = demand + self.crank_inertia * ratio * acceleration
        # Uphill launches may need to hold a moving speed through a short
        # interval before the next discrete speed becomes reachable.
        moving = (v1 >= v0) & (demand >= 0)
        base = (
            allowed
            & moving
            & (front >= 0)
            & (force <= traction)
            & (demand <= self.clutch_torque_limit)
        )
        if self.settings.launch_max_accel_mps2 is not None:
            base &= acceleration <= self.settings.launch_max_accel_mps2
        for option, rpm in enumerate(self.launch_rpms):
            lock = rpm / factor
            valid = base & (v0 < lock) & (v1 * factor <= engine.redline_rpm)
            if self.settings.launch_release_time_s is not None:
                max_accel = (
                    lock - self.settings.start_speed_mps
                ) / self.settings.launch_release_time_s
                valid &= acceleration <= max_accel
            valid &= demand <= self.engine.limits(rpm, density)[1]
            locked_rpm = np.maximum(rpm, (lock + v1) * factor / 2)
            valid &= (v1 <= lock) | (
                locked_demand <= self.engine.limits(locked_rpm, density)[1]
            )
            rows, cols = np.nonzero(valid)
            if not len(rows):
                continue
            start, end = v0[rows, cols], v1[rows, cols]
            travel = duration[rows, cols]
            slip = travel * np.divide(
                lock - start,
                end - start,
                out=np.ones_like(travel),
                where=end > lock,
            )
            _, load, flow = self.engine.operate(rpm, demand[rows, cols], density)
            _, _, locked_flow = self.engine.operate(
                locked_rpm[rows, cols], locked_demand[rows, cols], density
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
                end < lock, self.launch_node(option, cols), self.node(1, cols)
            )
            yield Edges(
                self.launch_node(option, rows),
                heads,
                costs,
                elapsed,
                fuel,
                load,
                np.zeros(len(rows)),
                force[rows, cols],
                np.ones(len(rows)),
            )

    def segment(
        self,
        length,
        loads,
        headwind,
        band,
        ends_route,
        stop_at_end=False,
        wait_s=0.0,
        curvature=0.0,
        grip_scale=1.0,
        pair=None,
        *,
        starting=False,
    ):
        """Edges of one interval between grid speeds, or between ``pair`` speeds.

        ``pair`` holds broadcast start and end speed arrays, which lets the
        exact physics evaluate any continuous plan, not only grid speeds.
        """
        v0, v1 = (self.v0, self.v1) if pair is None else pair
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
            & (duration + wait_s <= self.edge_time_limit_s)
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
        tracking = self.tracking_cost(v0, v1, duration, band)
        base_cost = (tracking + self.time_weight * duration) / self.time_scale
        if curvature:
            _, fraction = self.corner_load(v0, v1, curvature, grip)
            capacity = self.corner_force_limit(fraction, curvature, grip)
            allowed &= abs(force) <= capacity
            traction = np.minimum(traction, capacity)
            base_cost += self.corner_cost(fraction, duration)
        blocks = []
        valid_open = allowed & (force <= 0)
        coast_rows, coast_cols = np.nonzero(valid_open)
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
                    duration[coast_rows, coast_cols]
                    >= clicks * vehicle.drivetrain.click_time_s
                    if clicks
                    else slice(None)
                )
                r, c = coast_rows[keep], coast_cols[keep]
                costs = coast_costs[r, c] + clicks * SHIFT_COST_S / self.time_scale
                zeros = np.zeros(len(r))
                blocks.append(
                    Edges(
                        self.coast_node(prior, r),
                        self.node(-gear, c),
                        costs,
                        duration[r, c],
                        coast_fuel[r, c],
                        zeros,
                        -force[r, c],
                        zeros,
                        np.ones(len(r)),
                    )
                )
            ratio = self.wheel_torque_ratios[gear - 1]
            factor = self.rpm_factors[gear - 1]
            rpm = mean_speed * factor
            full = self.engine.limits(rpm, density)[1]
            # Damp high-RPM drive near the governor.
            governor = np.clip((engine.redline_rpm - rpm) / 150, 0, 1)
            crank_torque = self.crank_inertia * ratio * acceleration
            usable_rpm = (
                (v0 * factor <= engine.redline_rpm)
                & (v1 * factor <= engine.redline_rpm)
                & ((v0 * factor >= engine.idle_rpm) | (force <= 0))
                & ((rpm >= 1.15 * engine.idle_rpm) | (force <= 0) | (gear == 1))
            )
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
                rows, cols = np.nonzero(valid)
                if not len(rows):
                    continue
                demand, rpm_rc = demand[rows, cols], rpm[rows, cols]
                shaft, load, flow = self.engine.operate(rpm_rc, demand, density)
                wheel = shaft - crank_torque[rows, cols]
                drive = wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency)
                work_rc = work[rows, cols] if np.ndim(work) else work
                share_rc = share[rows, cols]
                net_drive = drive * share_rc - work_rc / length
                brakes = np.maximum(0, net_drive - force[rows, cols])
                keep = (brakes <= brake_capacity + 1e-9) & (
                    drive <= traction[rows, cols] + 1e-9
                )
                if curvature:
                    keep &= abs(drive) <= capacity[rows, cols] + 1e-9
                keep &= np.abs(wheel) <= self.clutch_torque_limit + 1e-9
                keep &= (drive <= 0) | (front[rows, cols] >= 0)
                if prior < 0:
                    # Braking through re-engagement matches braking declutched
                    # and engaging in the next interval, so omit it to bound the graph.
                    keep &= brakes <= 1e-9
                delay_rc = delay[rows, cols] if np.ndim(delay) else delay
                duration_rc = duration[rows, cols]
                fuel = flow * engaged[rows, cols] + idle_flow * np.minimum(
                    duration_rc, delay_rc
                )
                tip_cost = 0.0
                if prior != gear:
                    # The throttle was closed for the shift or the glide.
                    tip_cost, extra = self.tip_in(
                        np.maximum(v0[rows, cols] * factor, engine.idle_rpm),
                        load,
                        flow,
                        engaged[rows, cols],
                    )
                    fuel = fuel + extra
                costs = (
                    base_cost[rows, cols]
                    + self.fuel_weight * fuel / self.fuel_scale
                    + self.brake_cost(brakes, brake_capacity, duration_rc)
                    + self.rev_cost(
                        v0[rows, cols] * factor, v1[rows, cols] * factor, duration_rc
                    )
                    + self.lug_cost(rpm_rc, load, engaged[rows, cols])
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
                        self.node(prior, rows[keep]),
                        self.node(gear, cols[keep]),
                        costs[keep],
                        duration_rc[keep],
                        fuel[keep],
                        load[keep],
                        brakes[keep],
                        net_drive[keep],
                        np.ones(int(keep.sum())),
                    )
                )
        blocks.extend(
            self.launch_edges(
                v0,
                v1,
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
        edges = join_edges(blocks)
        if wait_s:
            start_off = (
                self.vehicle.start_stop.enabled
                and wait_s >= self.vehicle.start_stop.minimum_stop_s
            )
            wait_fuel = (
                idle_flow * self.vehicle.start_stop.restart_fuel_idle_s
                if start_off
                else idle_flow * wait_s
            )
            wait_cost = self.time_weight * wait_s / self.time_scale + (
                self.fuel_weight * wait_fuel / self.fuel_scale
            )
            edges = replace(
                edges,
                costs=edges.costs + wait_cost,
                time_s=edges.time_s + wait_s,
                fuel_kg=edges.fuel_kg + wait_fuel,
            )
        return edges

    def replay(self, index, v0, v1, previous_gear, gear):
        """Exact physics of one interval between any two speeds.

        Gears are negative when declutched. Returns a plan row followed by the
        interval's objective cost, or None if the transition is infeasible.
        """
        edges = self.segment(
            *self.segments[index],
            pair=(np.array([[v0]]), np.array([[v1]])),
            starting=index == 0 and self.settings.start_speed_mps == 0,
        )
        option = self.launch_option(gear)
        previous_option = self.launch_option(previous_gear)
        state = (
            self.node(gear, 0) if option is None else self.launch_node(option, 0)
        ) // self.speed_count
        if previous_option is not None:
            tail = self.launch_node(previous_option, 0)
        elif gear > 0:
            tail = self.node(previous_gear, 0)
        else:
            tail = self.coast_node(abs(previous_gear), 0)
        prior = tail // self.speed_count
        size = self.speed_count
        match = np.flatnonzero(
            (edges.tails // size == prior) & (edges.heads // size == state)
        )
        if not len(match):
            return None
        k = match[np.argmin(edges.costs[match])]
        row = (index, float(v0), float(v1), previous_gear, gear) + tuple(
            float(getattr(edges, name)[k])
            for name in ("time_s", "fuel_kg", "load", "brake_n", "drive_n")
        )
        return row, float(edges.costs[k])

    def build(self, progress=None):
        size = self.layer_size
        blocks = []
        transition_count = 0
        reachable = np.zeros((len(self.stations), size), dtype=bool)
        reachable[0, self.source] = True
        if (
            self.settings.start_speed_mps * self.rpm_factors[0]
            < self.vehicle.engine.idle_rpm
        ):
            starts = self.launch_node(
                np.arange(len(self.launch_rpms)), self.source % self.speed_count
            )
            reachable[0, starts] = True
            zeros = np.zeros(len(starts))
            blocks.append(
                Edges(
                    np.full(len(starts), self.source),
                    starts,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                )
            )
        template = lru_cache(maxsize=12)(self.segment)
        # The size projection needs only the glides that start in its first
        # intervals. The rest, the slow part, waits until it has passed, so an
        # oversized grid fails in seconds instead of after every glide.
        projected = max(20, len(self.segments) // 20)
        glides = self.all_glides(0, min(projected, len(self.segments)))
        glide_layers = None if glides is None else glides.tails // size
        graph = StageProgress(progress, "graph", len(self.segments))
        for index, segment in enumerate(self.segments):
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
                        glides = rest if glides is None else join_edges([glides, rest])
                        glide_layers = glides.tails // size
                graph.advance(index)
            active_nodes = np.flatnonzero(reachable[index, : self.physical_nodes])
            if (
                not len(active_nodes)
                and not reachable[index, self.launch_nodes :].any()
            ):
                continue
            if index and (self.stop_at[index - 1] or index in self.signal_stations):
                stopped_speed = int(np.argmin(abs(self.speeds - STOP_SPEED)))
                sources = np.flatnonzero(reachable[index, : self.physical_nodes])
                sources = sources[sources % self.speed_count == stopped_speed]
                targets = self.launch_node(
                    np.arange(len(self.launch_rpms)), stopped_speed
                )
                if len(sources):
                    tails = np.repeat(sources, len(targets)) + index * size
                    heads = np.tile(targets, len(sources)) + index * size
                    zeros = np.zeros(len(tails))
                    blocks.append(
                        Edges(
                            tails,
                            heads,
                            zeros,
                            zeros,
                            zeros,
                            zeros,
                            zeros,
                            zeros,
                            zeros,
                        )
                    )
                    reachable[index, targets] = True
            # Share each unpowered edge between coupled and already-open
            # sources. The auxiliary node only has outgoing coast edges.
            coast_nodes = self.physical_nodes + active_nodes % (
                self.gear_count * self.speed_count
            )
            reachable[index, coast_nodes] = True
            zeros = np.zeros(len(active_nodes))
            blocks.append(
                Edges(
                    active_nodes + index * size,
                    coast_nodes + index * size,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                    zeros,
                )
            )
            transition_count += len(active_nodes)
            block = template(
                *segment, starting=index == 0 and self.settings.start_speed_mps == 0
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
                candidates.append(
                    Edges(*(getattr(glides, name)[low:high] for name in EDGE_TYPES))
                )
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
                kept = Edges(*(getattr(candidate, name)[active] for name in EDGE_TYPES))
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
        zeros = np.zeros(len(terminal))
        blocks.append(
            Edges(
                terminal,
                np.full(len(terminal), self.sink),
                zeros,
                zeros,
                zeros,
                zeros,
                zeros,
                zeros,
                np.ones(len(terminal)),
            )
        )
        return join_edges(blocks)

    def describe_gap(self, index):
        left, right = self.stations[index : index + 2]
        road = self.interval_road(left, right)
        nearby = [
            f"{event.kind.replace('_', ' ')} at {event.distance_m:.2f} m"
            for event in self.route.events
            if left - 25 <= event.distance_m <= right + 25
        ]
        if self.stop_at[index] or (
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

    def interval_road(self, left, right):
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


def path_rows(model, edges, path):
    """Per-interval rows of a solver path, expanding multi-interval glides.

    A row is (interval, v0, v1, previous gear, gear, duration, fuel, load,
    brake force, drive force). A negative gear means declutched. Expanded
    shifts append their timestamp, synchronization and cost in a ShiftPhase.
    """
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
                    float(edges.costs[edge]),
                )
            )
        elif span == 1:
            rows.append(
                (
                    start,
                    v0,
                    v1,
                    previous_gear,
                    engaged_gear,
                    float(edges.time_s[edge]),
                    float(edges.fuel_kg[edge]),
                    float(edges.load[edge]),
                    float(edges.brake_n[edge]),
                    float(edges.drive_n[edge]),
                )
            )
        else:
            for k, row in enumerate(
                model.expand_glide(start, span, v0, v1, engaged_gear)
            ):
                rows.append(
                    (row[0], row[1], row[2])
                    + ((previous_gear if k == 0 else engaged_gear), engaged_gear)
                    + row[3:]
                )
        node = head
    if edges.tails[path[-1]] != node or edges.heads[path[-1]] != model.sink:
        raise RuntimeError("The solver route plan did not reach its terminal state.")
    return rows


def plan_result(model, rows):
    """Serialize per-interval rows and derive the summaries from them."""
    vehicle, engine = model.vehicle, model.vehicle.engine
    time = fuel = slip_s = slip_j = 0.0
    acceleration_to_50 = None
    tracking = Tracking() if model.targets else None
    energy = dict.fromkeys(
        ("drive_j", "aero_j", "rolling_j", "grade_j", "brake_j"), 0.0
    )
    plan, telemetry, rpm_trace, shifts = [], [], [], []
    peak_speed = model.settings.start_speed_mps
    if len(rows) != len(model.segments) or [row[0] for row in rows] != list(
        range(len(model.segments))
    ):
        raise RuntimeError("The solver did not cover every route interval once.")
    for row in rows:
        (
            index,
            v0,
            v1,
            previous_mode,
            mode,
            duration,
            mass,
            load,
            brake,
            drive,
        ) = row[:10]
        phase = row[10] if len(row) > 10 else None
        total_duration = duration
        wait_s = model.wait_at[index]
        wait_fuel = model.wait_fuel_at[index]
        engine_off_wait = model.wait_engine_off[index]
        duration = total_duration - wait_s
        left, right = model.stations[index : index + 2]
        clutch = mode > 0 and phase is None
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
        option = model.launch_option(previous_mode)
        launch_rpm = None if option is None else model.launch_rpms[option]
        launch = launch_rpm is not None
        delay = 0.0
        sync_time = phase.sync_s if phase else 0.0
        heat = phase.heat_j if phase else 0.0
        if launch and index == 0 and model.settings.start_speed_mps == 0:
            delay, _ = model.spin_up(launch_rpm, loads.density)
        if clutch and not launch and mode != previous_mode:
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
            )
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

        def position(offset):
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

        def interval_rpm(offset):
            if not clutch:
                return engine.idle_rpm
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
        if delay:
            free_start = (
                max(engine.idle_rpm, v0 * model.rpm_factors[previous_mode - 1])
                if previous_mode > 0 and not launch
                else engine.idle_rpm
            )
            rpm_points.append((0.0, free_start, False))
        rpm_points.append((delay, interval_rpm(delay), clutch and delay >= lock_time))
        if delay < lock_time < duration:
            rpm_points.append((lock_time, interval_rpm(lock_time), True))
        rpm_points.append(
            (duration, interval_rpm(duration), clutch and duration >= lock_time)
        )
        if phase and phase.locks_at_end:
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
            "rpm": rpm,
            "load": load,
            "brake": brake_fraction,
            "fuel_kg_s": max(0.0, mass - wait_fuel) / max(duration, 1e-9),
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
                "duration_s": total_duration,
                "motion_duration_s": duration,
                "event_wait_s": wait_s,
                "engine_off_wait": engine_off_wait,
                "fuel_kg": mass,
                "brake_force_n": brake,
                "drive_force_n": drive,
                "clutch_slip_s": slip_duration,
                "clutch_slip_j": heat,
                "launch_rpm": launch_rpm,
                "spanning_shift": phase is not None,
                **controls,
            }
        )
        time += total_duration
        fuel += mass
    finish_speed = rows[-1][2]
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
            "event_wait_s": sum(model.wait_at),
            "engine_off_wait_s": sum(
                wait
                for wait, off in zip(model.wait_at, model.wait_engine_off, strict=True)
                if off
            ),
            "event_stops": sum(model.stop_at),
            "start_stop_restarts": sum(model.wait_engine_off),
            "restart_fuel_l": sum(
                fuel
                for fuel, off in zip(
                    model.wait_fuel_at, model.wait_engine_off, strict=True
                )
                if off
            )
            / vehicle.fuel.density_kg_l,
            "launch_rpm": plan[0]["launch_rpm"],
            "declutched_time_s": sum(
                step["event_wait_s"]
                + (0 if step["clutch"] else step["motion_duration_s"])
                for step in plan
            ),
            "clutch_engagements": sum(
                not left["clutch"] and right["clutch"]
                for left, right in zip(plan, plan[1:])
            ),
            "energy_j": energy,
            "energy_residual_j": energy["drive_j"]
            - sum(value for key, value in energy.items() if key != "drive_j")
            - kinetic_delta,
        },
    }
    if tracking:
        result["speed_tracking"] = {
            **asdict(tracking),
            "reference_rmse_mps": 10
            * sqrt(tracking.tracking_integral / max(1e-9, time - sum(model.wait_at))),
        }
    if model.goal is not None:
        result["goal"] = {"target_s": model.goal, "difference_s": time - model.goal}
    return result


def refinement_detail(info, gain, coarsened_to):
    """Plain description of the continuous refinement that produced a plan."""
    text = ""
    if coarsened_to is not None:
        text = (
            f"The route needed a coarser {coarsened_to:g} m/s speed grid to fit in "
            "memory. "
        )
    return text + (
        f"Continuous speeds for the grid plan's gear and clutch sequence "
        f"({info['solve_s']} s) scored {gain:.1%} better after the exact physics "
        "check."
    )


def build_graph(effective, vehicle, settings, curve, signals=(), progress=None):
    # Long routes coarsen the speed grid until the graph fits in memory, and
    # then recover precision with continuous speeds (see speed_lp).
    step, coarsened_to = settings.speed_step_mps, None
    grid_scale = 1.0
    while True:
        grid_settings = settings.model_copy(update={"speed_step_mps": step})
        model = RouteModel(
            effective, vehicle, grid_settings, curve, grid_scale, signals
        )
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


def _solve_single(effective, vehicle, settings, curve, progress=None):
    model, edges, metadata, coarsened_to = build_graph(
        effective, vehicle, settings, curve, progress=progress
    )
    if edges is None:
        return {
            "feasible": False,
            "reason": model.unreachable_reason,
            "solver": {**metadata, "name": "Route model", "status": "infeasible"},
        }
    time_penalty = None
    if model.goal is not None:
        ratios = np.r_[
            0, np.geomspace(0.01, max(0.011, model.time_limit_s / model.goal), 36)
        ]
        slopes = 10 * ratios / model.goal
        time_penalty = slopes, -5 * ratios**2 - slopes * model.goal
    path_stage = StageProgress(progress, "path", 1)
    path_stage.advance(0)
    solution = solve_path(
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
            time_penalty,
            edges.tails // model.layer_size,
        ),
        progress=progress,
    )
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
    rows = path_rows(model, edges, solution.path)
    mode = settings.continuous_speeds
    has_events = any(
        event.kind == "stop_sign"
        or event.kind == "traffic_light"
        and (event.mode or "probabilistic") != "open"
        for event in effective.events
    )
    if not has_events and (mode == "on" or mode == "auto" and coarsened_to is not None):
        refine_stage = StageProgress(progress, "refine", 1)
        refine_stage.advance(0)
        refinement, info = refine(model, rows, solution.objective, time_penalty)
        refine_stage.finish()
        solver["refinement"] = info
        if refinement is not None:
            rows = refinement.rows
            gain = 1 - refinement.cost / solution.objective
            solver.update(
                name=f"{solution.method} + GLOP linear program",
                status="feasible",
                objective=refinement.cost,
                best_bound=None,
                grid_objective=solution.objective,
                detail=refinement_detail(info, gain, coarsened_to),
            )
    if coarsened_to is not None and "GLOP" not in solver["name"]:
        note = (
            f"The route needed a coarser {coarsened_to:g} m/s speed grid to fit in "
            "memory."
        )
        solver["detail"] = " ".join(filter(None, [note, solver.get("detail")]))
    result = plan_result(model, rows)
    if has_events:
        note = "Continuous-speed LP refinement was skipped to preserve exact event stops and waits."
        solver["detail"] = " ".join(filter(None, [solver.get("detail"), note]))
    summary = result["summary"]
    if (
        abs(summary["energy_residual_j"])
        > 1e-7 * max(1, *map(abs, summary["energy_j"].values()))
        or summary["fuel_kg"] > model.initial_fuel + 1e-8
        or summary["travel_time_s"] > model.time_limit_s + 1e-7
    ):
        raise RuntimeError(
            "The selected route plan violates its physical or resource constraints."
        )
    return {**result, "solver": solver}


def signal_events(route):
    candidates = sorted(
        [
            event
            for event in route.events
            if event.kind == "traffic_light"
            and (event.mode or "probabilistic") == "probabilistic"
        ],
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


def solve(route, vehicle, settings, *, effective=None, curve=None, progress=None):
    effective = effective if effective is not None else route
    effective = grid_route(effective, settings.step_min_m)
    curve = curve if curve is not None else estimate_curve(vehicle.engine)
    signals = signal_events(effective)
    if not signals:
        return _solve_single(effective, vehicle, settings, curve, progress)
    return solve_signals(effective, vehicle, settings, curve, signals, progress)


def expected_goal(model, time):
    """Expected arrival against the target; empty when no target is set."""
    if model.goal is None:
        return {}
    return {"goal": {"target_s": model.goal, "difference_s": time - model.goal}}


def solve_signals(route, vehicle, settings, curve, signals, progress=None):
    model, edges, metadata, coarsened = build_graph(
        route, vehicle, settings, curve, signals, progress=progress
    )
    solver = {
        **metadata,
        "name": "Backward signal policy",
        "detail": (
            "Signal states can affect controls at the first station within visibility. "
            "Pooled-label search, SCIP and continuous-speed LP refinement are skipped."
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
    stopped = (
        model.speeds[np.arange(model.layer_size) % model.speed_count] == STOP_SPEED
    )

    def open_launch(tail, head):
        # At an open light the rider can also creep through in first gear.
        in_first = tail // model.speed_count % model.gear_count == 0
        return (head < model.launch_nodes) | in_first

    policy = SignalPolicy(
        edges,
        model.layer_size,
        model.source,
        model.sink,
        stopped,
        open_launch,
        model.signals,
    )
    cycle_model = any(light.cycle for light in model.timed_signals)
    if cycle_model:
        policy = CyclePolicy(
            policy,
            model.stations,
            model.speeds[np.arange(model.layer_size) % model.speed_count],
            model.timed_signals,
            settings.stop_deceleration_mps2,
            settings.signal_bucket_s,
        )
        solver["name"] = "Backward signal cycle policy"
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

    score, time, fuel, decisions, time_price, fuel_price = selected
    priced = bool(time_price or fuel_price or (model.goal and time > model.goal))
    solver.update(
        status="feasible" if priced else "optimal", transitions=len(edges.tails)
    )
    if priced:
        solver["detail"] += (
            " The arrival target, safety time bound and fuel limit use priced policy candidates."
        )
    if cycle_model:
        return cycle_result(
            model, edges, policy, decisions, solver, score, time, fuel, progress
        )

    probabilities = [signal.probability for signal in model.signals]
    likely = sum(
        1 << i for i, probability in enumerate(probabilities) if probability >= 0.5
    )
    assignments = {
        "all_open": 0,
        "all_closed": (1 << len(signals)) - 1,
        "most_likely": likely,
    }

    def weight(outcome):
        return float(
            np.prod(
                [
                    probability if outcome & (1 << i) else 1 - probability
                    for i, probability in enumerate(probabilities)
                ]
            )
        )

    def follow(outcome):
        path = policy.follow(decisions, outcome)
        if path is None:
            return None, (), None
        closed = [
            signal for i, signal in enumerate(model.signals) if outcome & (1 << i)
        ]
        totals = {
            "travel_time_s": float(edges.time_s[path].sum())
            + sum(s.wait_s for s in closed),
            "fuel_kg": float(edges.fuel_kg[path].sum())
            + sum(s.fuel_kg for s in closed),
            "score": float(edges.costs[path].sum()) + sum(s.cost for s in closed),
        }
        return path, closed, totals

    traces, cache = {}, {}
    for name, outcome in assignments.items():
        if outcome not in cache:
            path, closed, totals = follow(outcome)
            if path is None:
                cache[outcome] = {
                    "feasible": False,
                    "reason": "The selected signal outcome has zero probability and no feasible trace.",
                }
            else:
                scenario_model = copy(model)
                scenario_model.stop_at = model.stop_at.copy()
                scenario_model.wait_at = model.wait_at.copy()
                scenario_model.wait_fuel_at = model.wait_fuel_at.copy()
                scenario_model.wait_engine_off = model.wait_engine_off.copy()
                rows = path_rows(model, edges, path)
                for signal in closed:
                    station = signal.station
                    scenario_model.stop_at[station - 1] = True
                    scenario_model.wait_at[station] = signal.wait_s
                    scenario_model.wait_fuel_at[station] = signal.fuel_kg
                    scenario_model.wait_engine_off[station] = signal.engine_off
                    row = rows[station]
                    rows[station] = (
                        *row[:5],
                        row[5] + signal.wait_s,
                        row[6] + signal.fuel_kg,
                        *row[7:],
                    )
                result = plan_result(scenario_model, rows)
                summary = result["summary"]
                if abs(summary["energy_residual_j"]) > 1e-7 * max(
                    1, *map(abs, summary["energy_j"].values())
                ):
                    raise RuntimeError(
                        "The selected signal trace violates its energy balance."
                    )
                cache[outcome] = {
                    **result,
                    "solver": {**solver, "objective": totals["score"]},
                }
        traces[name] = {**cache[outcome], "expected_weight": weight(outcome)}

    exact = len(signals) <= 6
    if exact:
        counts = {outcome: weight(outcome) for outcome in range(1 << len(signals))}
    else:
        rng = np.random.default_rng(0)
        draws = rng.random((128, len(signals))) < probabilities
        sample_counts = Counter(
            sum(1 << int(i) for i in np.flatnonzero(draw)) for draw in draws
        )
        counts = {
            outcome: count / len(draws) for outcome, count in sample_counts.items()
        }
    outcomes = []
    for outcome, probability in counts.items():
        if probability == 0:
            continue
        _, _, totals = follow(outcome)
        if totals is None:
            raise RuntimeError("A possible signal outcome has no riding plan.")
        outcomes.append(
            {
                "probability": probability,
                "closed_at_m": [
                    event.distance_m
                    for i, event in enumerate(signals)
                    if outcome & (1 << i)
                ],
                **totals,
            }
        )
    result = dict(traces["most_likely"])
    result.update(
        solver={**solver, "objective": score},
        expected={
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / vehicle.fuel.density_kg_l,
            "score": score,
            "evaluation": "The policy reacts at the first control station within sight of each light. Totals average all possible outcomes.",
            **expected_goal(model, time),
        },
        scenarios=traces,
        signal_outcomes={
            "method": "exact" if exact else "sampled",
            "decision_stations_m": [
                model.stations[signal.reveal] for signal in model.signals
            ],
            "outcomes": outcomes,
        },
    )
    return result


def cycle_result(
    model, edges, policy, decisions, solver, score, time, fuel, progress=None
):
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
    first = render_cycle_trace(model, edges, saved[0], solver)
    return {
        **first,
        "solver": {**solver, "objective": score},
        "expected": {
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / density,
            "score": score,
            "evaluation": "The backward pass averages the observed signal cycles. The spread comes from seeded policy replays.",
            **expected_goal(model, time),
        },
        "signal_replay": pack_cycle_draws(model, edges, saved),
        "signal_spread": signal_spread(totals),
        "scenarios": {
            "most_likely": first,
            "all_open": render_cycle_trace(model, edges, opened, solver),
            "all_closed": render_cycle_trace(model, edges, worst, solver),
        },
    }


def render_cycle_trace(model, edges, sample, solver):
    if sample is None:
        return {
            "feasible": False,
            "reason": "The sampled policy replays did not find a trip that reached every light on green.",
        }
    seed, path, waits, signals, value = sample
    scenario = copy(model)
    scenario.stop_at = model.stop_at.copy()
    scenario.wait_at = model.wait_at.copy()
    scenario.wait_fuel_at = model.wait_fuel_at.copy()
    scenario.wait_engine_off = model.wait_engine_off.copy()
    rows = path_rows(model, edges, path)
    for station, seconds, mass, off in waits:
        scenario.stop_at[station - 1] = True
        scenario.wait_at[station] = seconds
        scenario.wait_fuel_at[station] = mass
        scenario.wait_engine_off[station] = off
        row = rows[station]
        rows[station] = (*row[:5], row[5] + seconds, row[6] + mass, *row[7:])
    result = plan_result(scenario, rows)
    summary = result["summary"]
    if abs(summary["energy_residual_j"]) > 1e-7 * max(
        1, *map(abs, summary["energy_j"].values())
    ):
        raise RuntimeError("A sampled signal trace violates its energy balance.")
    return {
        **result,
        "solver": {**solver, "objective": value},
        "signal_seed": seed,
        "signal_timeline": signals,
    }


def pack_cycle_draws(model, edges, samples):
    """Persist only the graph edges used by the replay bank."""
    used = np.unique(np.concatenate([sample[1] for sample in samples]))
    payload = {
        "speed_step_mps": model.settings.speed_step_mps,
        "grid_scale": model.grid_scale,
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


def signal_spread(totals):
    p10, p90 = np.quantile(totals, [0.1, 0.9], axis=0)
    fields = ("travel_time_s", "fuel_l", "score")
    return {
        "draws": len(totals),
        "mean": dict(zip(fields, totals.mean(axis=0), strict=True)),
        "p10": dict(zip(fields, p10, strict=True)),
        "p90": dict(zip(fields, p90, strict=True)),
    }


def replay_cycle_draw(result, index, route, vehicle, settings, curve, *, draws=None):
    archive = result.get("signal_replay")
    if not archive:
        raise ValueError("This result has no sampled signal trips.")
    payload = loads(decompress(b64decode(archive)))
    samples = payload["samples"]
    if not 0 <= index < len(samples):
        raise ValueError("The sampled trip index is outside this run.")
    if draws is not None and not 1 <= draws <= len(samples):
        raise ValueError("The requested draw count exceeds the saved sampling bank.")
    model = RouteModel(
        route,
        vehicle,
        settings.model_copy(update={"speed_step_mps": payload["speed_step_mps"]}),
        curve,
        payload["grid_scale"],
        signal_events(route),
    )
    edges = Edges(
        *(
            np.asarray(values, dtype=EDGE_TYPES[field])
            for field, values in zip(EDGE_TYPES, payload["edges"], strict=True)
        )
    )
    seed, path, waits, timeline, score = samples[index]
    edge_ids = np.frombuffer(b64decode(path), dtype="<i4")
    trace = render_cycle_trace(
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
