"""Route-wide optimal control delegated to compiled graph and MIP solvers."""

from dataclasses import asdict, dataclass
from functools import lru_cache
from math import ceil, sqrt

import numpy as np

from .domain import RPM_TO_RAD_S, Route, RouteLookup, Settings, Vehicle, normalize_route
from .physics import (
    AIR_REFERENCE,
    TorqueCurve,
    clamp,
    engine_output,
    estimate_curve,
    overall_ratios,
    powered_fuel_flow,
    road_loads,
    rpm_per_mps,
)
from .solver_adapter import PathProblem, solve_path

MODEL_VERSION = "spatial-physics-v1"
OPTIMIZER_VERSION = "spatial-path-v1"
SHIFT_COST_S = 0.25
STOP_SPEED = 0.35
MAX_TRANSITIONS = 4_000_000


@dataclass(frozen=True, slots=True)
class Edges:
    tails: np.ndarray
    heads: np.ndarray
    costs: np.ndarray
    time_s: np.ndarray
    fuel_kg: np.ndarray
    throttle: np.ndarray
    brake_n: np.ndarray
    drive_n: np.ndarray


def join_edges(blocks):
    return Edges(
        *[
            np.concatenate([getattr(block, name) for block in blocks])
            for name in Edges.__dataclass_fields__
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
                clamp(v0, minimum, maximum) - average,
                clamp(v1, minimum, maximum) - average,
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
    def __init__(
        self,
        route: Route,
        vehicle: Vehicle,
        settings: Settings,
        curve: TorqueCurve,
    ):
        if settings.initial_fuel_l > vehicle.chassis.tank_l:
            raise ValueError(
                "Starting fuel exceeds the selected motorcycle's tank capacity"
            )
        self.route = RouteLookup(route)
        self.vehicle = vehicle
        self.settings = settings
        self.curve = curve
        self.crank_inertia = (
            0.025  # Estimated inertia referred to the crankshaft, kg m².
        )
        self.clutch_torque_limit = (
            1.4 * curve.max_torque_nm
        )  # Referred to the crankshaft.
        self.ratios = overall_ratios(vehicle)
        self.rpm_factors = rpm_per_mps(vehicle)
        self.initial_fuel = settings.initial_fuel_l * vehicle.fuel.density_kg_l
        self.mass = vehicle.mass_kg(self.initial_fuel, settings.payload_kg)
        idle, redline = vehicle.engine.idle_rpm, vehicle.engine.redline_rpm
        self.launch_rpm = min(idle * 1.5, (idle + redline) / 2)
        self.targets = settings.use_route_targets and self.route.has_speed
        self.finish_band = (
            self.route.band_at(self.route.knots[-2] if len(self.route.knots) > 1 else 0)
            if self.targets
            else None
        )
        self.goal = settings.active_time_goal(route)
        self.initial_gear = next(
            (
                i
                for i, f in enumerate(self.rpm_factors, 1)
                if settings.start_speed_mps * f <= vehicle.engine.redline_rpm * 0.8
            ),
            len(self.ratios),
        )
        self.time_limit_s = min(28800, 90 + self.route.length / 2)
        self.time_scale = self.route.length / 14
        self.fuel_scale = self.route.length * 0.000025 * self.vehicle.fuel.density_kg_l
        weights = {
            "economy": (1, 0),
            "performance": (0, 1),
            "balanced": (self.settings.fuel_weight, 1 - self.settings.fuel_weight),
        }
        self.fuel_weight, self.time_weight = weights[self.settings.objective]
        redline = self.vehicle.engine.redline_rpm
        powered_limit = redline / self.rpm_factors[-1]
        # Keep the solver control grid separate from the authored route grid.
        # A typical control interval can contain the driveline's shift delay.
        self.step_m = max(
            self.settings.step_m,
            12.5,
            1.3 * powered_limit * self.vehicle.drivetrain.shift_time_s,
            self.route.length / 1000,
        )
        self.stations = sorted(
            {
                min(i * self.step_m, self.route.length)
                for i in range(ceil(self.route.length / self.step_m))
            }
            | {0.0, *self.route.knots}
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
        speed_step = max(1.0, powered_limit / 42)
        powered_speeds = np.arange(0, powered_limit, speed_step)
        coast_speeds = np.linspace(
            powered_limit,
            coast_limit,
            min(12, ceil((coast_limit - powered_limit) / speed_step) + 1),
        )
        extras = [self.settings.start_speed_mps, STOP_SPEED, *coast_speeds]
        if self.finish_band:
            extras.append(self.finish_band[0])
        self.speeds = np.unique(np.round(np.r_[powered_speeds, extras], 9))
        self.speed_count = len(self.speeds)
        self.gear_count = len(self.ratios)
        self.layer_size = 2 * self.gear_count * self.speed_count
        start_speed_index = int(
            np.argmin(abs(self.speeds - self.settings.start_speed_mps))
        )
        self.source = self.node(self.initial_gear, True, start_speed_index)
        self.sink = len(self.stations) * self.layer_size
        self.v0, self.v1 = np.broadcast_arrays(
            self.speeds[:, None], self.speeds[None, :]
        )
        self.mean_speed = (self.v0 + self.v1) / 2
        self.wheel_torque_ratios = (
            np.array(self.ratios) / self.vehicle.chassis.wheel_radius_m
        )
        self.engine_tables = [
            self.engine_table(gear) for gear in range(1, self.gear_count + 1)
        ]

    def node(self, gear, clutch, speed_index):
        return (2 * (gear - 1) + int(clutch)) * self.speed_count + speed_index

    def decode(self, node):
        state, speed_index = divmod(int(node) % self.layer_size, self.speed_count)
        gear, clutch = divmod(state, 2)
        return float(self.speeds[speed_index]), gear + 1, bool(clutch)

    def engine_table(self, gear):
        engine, curve = self.vehicle.engine, self.curve
        rpm = self.mean_speed * self.rpm_factors[gear - 1]
        if gear == 1:
            rpm = np.where(rpm < engine.idle_rpm, self.launch_rpm, rpm)
        values, indices = np.unique(rpm, return_inverse=True)
        closed, full = [
            [
                engine_output(
                    engine, curve, float(value), throttle, AIR_REFERENCE, coupled=True
                )
                for value in values
            ]
            for throttle in (0.0, 1.0)
        ]

        def expand(series):
            return np.asarray(series)[indices].reshape(rpm.shape)

        return (
            rpm,
            expand([point.torque_nm for point in closed]),
            expand([point.torque_nm for point in full]),
            expand([point.fuel_kg_s for point in closed]),
        )

    def segment(self, length, loads, headwind, band, ends_route):
        vehicle = self.vehicle
        engine = vehicle.engine
        density_scale = loads.density / AIR_REFERENCE
        efficiency = vehicle.drivetrain.efficiency
        idle_flow = engine.idle_fuel_gps / 1000 * density_scale
        grip = vehicle.chassis.grip_coefficient * loads.normal_n
        brake_capacity = min(grip, vehicle.chassis.brake_limit_mps2 * self.mass)
        air_speed = self.mean_speed + headwind
        aero_force = (
            0.5
            * loads.density
            * vehicle.chassis.drag_area_m2
            * air_speed
            * abs(air_speed)
        )
        acceleration = (self.v1**2 - self.v0**2) / (2 * length)
        force = self.mass * acceleration + loads.grade_n + loads.rolling_n + aero_force
        duration = np.divide(
            length,
            self.mean_speed,
            out=np.zeros_like(self.mean_speed),
            where=self.mean_speed > 0,
        )
        allowed = (
            (duration > 0)
            & (duration <= self.time_limit_s)
            & (force >= -brake_capacity)
        )
        if ends_route and self.settings.finish == "stop":
            allowed &= self.v1 == STOP_SPEED
        elif ends_route and self.finish_band:
            allowed &= self.v1 >= self.finish_band[0] - 1e-8
        else:
            allowed &= self.v1 >= 1
        tracking = np.zeros_like(force)
        if band:
            lower, target, upper = band
            below, below_sq = positive_moments(lower - self.v0, lower - self.v1)
            above, above_sq = positive_moments(self.v0 - upper, self.v1 - upper)
            start, end = self.v0 - target, self.v1 - target
            reference_sq = (start**2 + start * end + end**2) / 3
            reference_sq -= below_sq + 2 * (target - lower) * below
            reference_sq -= above_sq + 2 * (upper - target) * above
            tracking = (
                duration
                / 100
                * (
                    self.settings.below_weight * below_sq
                    + self.settings.above_weight * above_sq
                    + self.settings.reference_weight * np.maximum(0, reference_sq)
                )
            )
        base_cost = (tracking + self.time_weight * duration) / self.time_scale
        blocks = []
        for gear in range(1, self.gear_count + 1):
            valid_open = allowed & (force <= 0)
            coast_fuel = idle_flow * duration
            rows, cols = np.nonzero(valid_open)
            costs = base_cost + self.fuel_weight * coast_fuel / self.fuel_scale
            for from_clutch in (False, True):
                blocks.append(
                    Edges(
                        self.node(gear, from_clutch, rows),
                        self.node(gear, False, cols),
                        costs[rows, cols],
                        duration[rows, cols],
                        coast_fuel[rows, cols],
                        np.zeros(len(rows)),
                        -force[rows, cols],
                        np.zeros(len(rows)),
                    )
                )

            rpm, closed, full, coupled_idle = self.engine_tables[gear - 1]
            ratio = self.wheel_torque_ratios[gear - 1]
            factor = self.rpm_factors[gear - 1]
            # Damp high-RPM drive near the governor.
            governor = np.clip((engine.redline_rpm - rpm) / 150, 0, 1)
            drive_limit = (
                np.minimum(full * density_scale * ratio * efficiency, grip) * governor
            )
            usable_rpm = (
                (self.v0 * factor <= engine.redline_rpm)
                & (self.v1 * factor <= engine.redline_rpm)
                & ((rpm >= 1.15 * engine.idle_rpm) | (force <= 0) | (gear == 1))
            )
            from_modes = [(gear, True), (gear, False)]
            from_modes += [
                (prior, True)
                for prior in (gear - 1, gear + 1)
                if 1 <= prior <= self.gear_count
            ]
            for prior, from_clutch in from_modes:
                shifting = prior != gear
                reconnect = shifting or not from_clutch
                difference = (
                    np.maximum(0, self.v0 * factor - engine.idle_rpm) * RPM_TO_RAD_S
                )
                sync_time = 0.28 + np.minimum(
                    0.45, self.crank_inertia * difference / self.clutch_torque_limit
                )
                delay = (vehicle.drivetrain.shift_time_s if shifting else 0) + (
                    sync_time if reconnect else 0
                )
                engaged = np.maximum(0, duration - delay)
                share = np.divide(
                    engaged, duration, out=np.zeros_like(duration), where=duration > 0
                )
                valid = (
                    allowed
                    & usable_rpm
                    & (force <= drive_limit * share)
                    & (engaged > 0)
                )
                if shifting:
                    # Leave a complete engagement interval before another
                    # spatial control boundary, especially near a standing start.
                    valid &= (self.v0 * factor >= 1.15 * engine.idle_rpm) & (
                        engaged >= 0.35
                    )
                rows, cols = np.nonzero(valid)
                if not len(rows):
                    continue
                required = np.divide(
                    force, share, out=np.zeros_like(force), where=share > 0
                )
                sync_work = 0
                if reconnect:
                    # Approximate engine spin-up work drawn at re-engagement.
                    sync_work = self.crank_inertia * difference**2 / 2
                    required += np.divide(
                        sync_work,
                        length * share,
                        out=np.zeros_like(force),
                        where=share > 0,
                    )
                    keep = required[rows, cols] <= drive_limit[rows, cols]
                    rows, cols = rows[keep], cols[keep]
                torque = (
                    required
                    / ratio
                    * np.where(required >= 0, 1 / efficiency, efficiency)
                )
                span = full - closed
                load = np.divide(
                    torque / density_scale - closed,
                    span,
                    out=np.zeros_like(span),
                    where=span > 0,
                )
                np.clip(load, 0, 1, out=load)
                shaft_torque = (closed + span * load) * density_scale
                drive = (
                    shaft_torque
                    * ratio
                    * np.where(shaft_torque >= 0, efficiency, 1 / efficiency)
                )
                brakes = np.maximum(0, drive * share - sync_work / length - force)
                keep = brakes[rows, cols] <= brake_capacity + 1e-9
                rows, cols = rows[keep], cols[keep]
                power = (
                    np.maximum(closed + span * load, 0)
                    * density_scale
                    * rpm
                    * RPM_TO_RAD_S
                )
                fuel = powered_fuel_flow(
                    engine, rpm, load, power, coupled_idle * density_scale
                ) * engaged + idle_flow * np.minimum(duration, delay)
                costs = base_cost + self.fuel_weight * fuel / self.fuel_scale
                if shifting:
                    costs = costs + SHIFT_COST_S / self.time_scale
                blocks.append(
                    Edges(
                        self.node(prior, from_clutch, rows),
                        self.node(gear, True, cols),
                        costs[rows, cols],
                        duration[rows, cols],
                        fuel[rows, cols],
                        load[rows, cols] ** (1 / 1.35),
                        brakes[rows, cols],
                        (drive * share - sync_work / length)[rows, cols],
                    )
                )
        return join_edges(blocks)

    def build(self):
        blocks = []
        transition_count = 0
        reachable = np.zeros(self.layer_size, dtype=bool)
        reachable[self.source] = True
        template = lru_cache(maxsize=12)(self.segment)
        final_layer = len(self.stations) - 1
        for index, (left, right) in enumerate(zip(self.stations, self.stations[1:])):
            road = self.route.at((left + right) / 2)
            loads = road_loads(road, self.vehicle, 0, self.mass)
            end = index + 1 == final_layer
            block = template(
                right - left,
                loads,
                road.headwind_mps,
                road.band if self.targets else None,
                end,
            )
            active = reachable[block.tails]
            tails, heads = block.tails[active], block.heads[active]
            if not len(tails):
                return None
            transition_count += len(tails)
            if transition_count > MAX_TRANSITIONS:
                raise ValueError(
                    "The optimization grid is too large. Increase the distance step or shorten the route."
                )
            reachable.fill(False)
            reachable[heads] = True
            blocks.append(
                Edges(
                    tails + index * self.layer_size,
                    heads + (index + 1) * self.layer_size,
                    block.costs[active],
                    block.time_s[active],
                    block.fuel_kg[active],
                    block.throttle[active],
                    block.brake_n[active],
                    block.drive_n[active],
                )
            )
        terminal = np.flatnonzero(reachable) + final_layer * self.layer_size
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
            )
        )
        return join_edges(blocks)


def plan_result(model, edges, path):
    """Serialize the selected edges and derive summaries from those edges."""
    vehicle, engine = model.vehicle, model.vehicle.engine
    time = fuel = slip_s = slip_j = 0.0
    acceleration_to_50 = None
    tracking = Tracking() if model.targets else None
    energy = dict.fromkeys(
        ("drive_j", "aero_j", "rolling_j", "grade_j", "brake_j"), 0.0
    )
    plan, telemetry, shifts = [], [], []
    peak_speed = model.settings.start_speed_mps
    node = model.source
    if len(path) != len(model.stations):
        raise RuntimeError(
            "The solver did not return one transition per route interval."
        )
    for index, edge in enumerate(path[:-1]):
        left, right = model.stations[index : index + 2]
        head = edges.heads[edge]
        if edges.tails[edge] != node or head // model.layer_size != index + 1:
            raise RuntimeError("The solver returned a discontinuous route plan.")
        v0, previous_gear, previous_clutch = model.decode(node)
        v1, gear, clutch = model.decode(head)
        node = head
        road = model.route.at((left + right) / 2)
        length, mid_speed = right - left, (v0 + v1) / 2
        loads = road_loads(road, vehicle, mid_speed, model.mass)
        duration = float(edges.time_s[edge])
        mass = float(edges.fuel_kg[edge])
        throttle = float(edges.throttle[edge])
        brake = float(edges.brake_n[edge])
        drive = float(edges.drive_n[edge])
        brake_fraction = brake / min(
            vehicle.chassis.grip_coefficient * loads.normal_n,
            model.mass * vehicle.chassis.brake_limit_mps2,
        )
        factor = model.rpm_factors[gear - 1]
        rpm = max(engine.idle_rpm, mid_speed * factor) if clutch else engine.idle_rpm
        launch = clutch and gear == 1 and v0 * factor < engine.idle_rpm
        slip_duration = heat = 0.0
        if launch and v1 > v0:
            slip_duration = duration * min(
                1, (engine.idle_rpm / factor - v0) / (v1 - v0)
            )
            launch_torque = throttle**1.35 * model.curve.max_torque_nm
            heat = (
                launch_torque
                * max(0, model.launch_rpm - (v0 * factor + engine.idle_rpm) / 2)
                * RPM_TO_RAD_S
                * slip_duration
            )
            rpm = max(rpm, model.launch_rpm)
        if clutch and (gear != previous_gear or not previous_clutch):
            sync_speed = max(0, v0 * factor - engine.idle_rpm) * RPM_TO_RAD_S
            slip_duration = min(
                duration,
                slip_duration
                + 0.28
                + min(
                    0.45, model.crank_inertia * sync_speed / model.clutch_torque_limit
                ),
            )
            heat += model.crank_inertia * sync_speed**2 / 2
        slip_s += slip_duration
        slip_j += heat
        if gear != previous_gear:
            delay = vehicle.drivetrain.shift_time_s
            acceleration = (v1 - v0) / duration
            shifts.append(
                {
                    "distance_m": left + v0 * delay + 0.5 * acceleration * delay**2,
                    "time_s": time + delay,
                    "gear": gear,
                }
            )
        if acceleration_to_50 is None and v0 < 50 / 3.6 <= v1:
            acceleration_to_50 = time + duration * (50 / 3.6 - v0) / (v1 - v0)
        peak_speed = max(peak_speed, v1)
        if tracking and road.band:
            tracking.add(road.band, v0, v1, duration)
        aero, rolling, grade = (
            load * length for load in (loads.aero_n, loads.rolling_n, loads.grade_n)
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
            "throttle": throttle,
            "brake": brake_fraction,
            "fuel_kg_s": mass / duration,
        }
        telemetry.append(
            {
                "distance_m": left,
                "time_s": time,
                "speed_mps": v0,
                "fuel_kg": fuel,
                **controls,
            }
        )
        plan.append(
            {
                "start_distance_m": left,
                "end_distance_m": right,
                "start_time_s": time,
                "start_speed_mps": v0,
                "end_speed_mps": v1,
                "duration_s": duration,
                "fuel_kg": mass,
                "brake_force_n": brake,
                "drive_force_n": drive,
                "clutch_slip_s": slip_duration,
                "clutch_slip_j": heat,
                **controls,
            }
        )
        time += duration
        fuel += mass
    if edges.tails[path[-1]] != node or edges.heads[path[-1]] != model.sink:
        raise RuntimeError("The solver route plan did not reach its terminal state.")
    finish_speed, _, _ = model.decode(node)
    telemetry[0]["gear"] = model.initial_gear
    telemetry.append(
        {
            **telemetry[-1],
            "distance_m": model.route.length,
            "time_s": time,
            "speed_mps": finish_speed,
            "fuel_kg": fuel,
        }
    )
    kinetic_delta = (
        0.5 * model.mass * (finish_speed**2 - model.settings.start_speed_mps**2)
    )
    result = {
        "feasible": True,
        "reason": None,
        "plan": plan,
        "telemetry": telemetry,
        "shifts": shifts,
        "summary": {
            "distance_m": model.route.length,
            "travel_time_s": time,
            "fuel_kg": fuel,
            "fuel_l": fuel / vehicle.fuel.density_kg_l,
            "max_speed_mps": peak_speed,
            "finish_speed_mps": finish_speed,
            "finish_kinetic_j": 0.5 * model.mass * finish_speed**2,
            "kinetic_delta_j": kinetic_delta,
            "acceleration_to_50_kph_s": acceleration_to_50,
            "clutch_slip_s": slip_s,
            "clutch_slip_j": slip_j,
            "energy_j": energy,
            "energy_residual_j": energy["drive_j"]
            - sum(value for key, value in energy.items() if key != "drive_j")
            - kinetic_delta,
        },
    }
    if tracking:
        result["speed_tracking"] = {
            **asdict(tracking),
            "reference_rmse_mps": 10 * sqrt(tracking.tracking_integral / time),
        }
    if model.goal is not None:
        result["goal"] = {"target_s": model.goal, "difference_s": time - model.goal}
    return result


def solve(route, vehicle, settings, *, effective=None, curve=None):
    effective = effective if effective is not None else normalize_route(route, settings)
    curve = curve if curve is not None else estimate_curve(vehicle.engine)
    model = RouteModel(effective, vehicle, settings, curve)
    metadata = {
        "control_step_m": model.step_m,
        "control_intervals": len(model.stations) - 1,
    }
    edges = model.build()
    if edges is None:
        return {
            "feasible": False,
            "reason": "No route plan satisfies the vehicle dynamics and terminal conditions on the solver grid.",
            "solver": {**metadata, "name": "Route model", "status": "infeasible"},
        }
    time_penalty = None
    if model.goal is not None:
        ratios = np.r_[
            0, np.geomspace(0.01, max(0.011, model.time_limit_s / model.goal), 36)
        ]
        slopes = 10 * ratios / model.goal
        time_penalty = slopes, -5 * ratios**2 - slopes * model.goal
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
        )
    )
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
    result = plan_result(model, edges, solution.path)
    summary = result["summary"]
    if (
        abs(summary["energy_residual_j"])
        > 1e-7 * max(1, abs(summary["energy_j"]["drive_j"]))
        or summary["fuel_kg"] > model.initial_fuel + 1e-8
        or summary["travel_time_s"] > model.time_limit_s + 1e-7
    ):
        raise RuntimeError(
            "The selected route plan violates its physical or resource constraints."
        )
    return {**result, "solver": solver}
