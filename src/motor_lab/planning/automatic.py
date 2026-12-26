"""Cars that pick their own gears, with a torque converter instead of a clutch.

The driver controls only the throttle and the brakes. The gearbox follows a shift
map, so each speed change leads to exactly one gear.
"""

from dataclasses import dataclass
from typing import Any

import numpy as np

from ..physics.forces import G, Loads
from ..physics.torque_curve import TorqueCurve
from ..units import RPM_TO_RAD_S, Numeric
from ..vehicles.gearbox import AutomaticGearbox
from .edges import Edges, EngineTrace, PlanRow, SpeedPairs, Wait, join_edges
from .route_model import GLIDE_SEGMENTS, STOP_SPEED, RouteModel

# A GM 6T40 converter measured by the EPA (SAE 2015-01-1140, Fig. 7). By speed
# ratio (gearbox over engine speed): torque multiplication, then engine speed for
# a given engine torque relative to a car held still.
SPEED_RATIO = np.array(
    [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.85, 0.9, 0.925, 0.95, 0.96, 0.98]
)
MULTIPLICATION = np.array(
    [1.81, 1.72, 1.63, 1.54, 1.45, 1.36, 1.27, 1.19, 1.1, 1.03, 1, 1, 1, 1, 1]
)
RELATIVE_SPEED = np.array(
    [1, 1, 1, 0.98, 0.98, 0.965, 0.96, 0.96, 0.975, 1.01, 1.12, 1.24, 1.63, 1.89, 3.5]
)
# The same gearbox's shift map (Fig. 2) with road speed turned into gearbox input
# speed, as a share of the engine speed at peak power. Shifts up at or above the
# first line and down below the second.
PEDAL = np.array([0.0, 0.2, 0.4, 0.6, 0.8, 1.0])
SHIFT_UP = np.array([0.27, 0.29, 0.47, 0.77, 0.93, 1.0])
SHIFT_DOWN = np.array([0.175, 0.175, 0.26, 0.44, 0.55, 0.60])
# Pedal position against engine power (Fig. 17): 8% to get going, then linear.
PEDAL_AT_NO_LOAD = 0.08


class Converter:
    """Fluid coupling that multiplies torque while the engine turns faster."""

    def __init__(self, gearbox: AutomaticGearbox, curve: TorqueCurve):
        extra = (MULTIPLICATION - 1) / (MULTIPLICATION[0] - 1)
        self.multiplication = 1 + (gearbox.stall_torque_ratio - 1) * extra
        # Held still at full throttle, the engine settles at the stall speed.
        stall = gearbox.stall_rpm * RPM_TO_RAD_S
        self.capacity = (
            float(curve.at(gearbox.stall_rpm)) / stall**2 / RELATIVE_SPEED**2
        )
        # Engine and gearbox speed for one unit of gearbox torque.
        self._engine = 1 / np.sqrt(self.multiplication * self.capacity)
        self._gearbox = SPEED_RATIO * self._engine

    def drive(self, speed: Numeric, torque: Numeric) -> tuple[Numeric, Numeric]:
        """Engine speed and torque that give this gearbox speed and torque.

        Speeds are in rad/s. The torque must not be negative.
        """
        root = np.sqrt(np.maximum(torque, 1e-9))
        engine = np.maximum(
            root * np.interp(speed / root, self._gearbox, self._engine),
            speed / SPEED_RATIO[-1],
        )
        ratio = speed / engine
        return engine, torque / np.interp(ratio, SPEED_RATIO, self.multiplication)

    def creep(self, speed: Numeric, engine: float) -> tuple[Numeric, Numeric]:
        """Gearbox and engine torque while the engine holds its idle speed."""
        ratio = np.clip(speed / engine, 0, 1)
        # The last measured point carries almost nothing; it fades to zero at 1.
        capacity = np.interp(ratio, np.r_[SPEED_RATIO, 1], np.r_[self.capacity, 0])
        load = capacity * engine**2
        return load * np.interp(ratio, SPEED_RATIO, self.multiplication), load


@dataclass(frozen=True, slots=True)
class Ride:
    """What the engine and brakes do over some intervals."""

    duration: np.ndarray
    fuel: np.ndarray
    load: np.ndarray
    brake: np.ndarray
    drive: np.ndarray
    spare: np.ndarray  # engine torque left; negative asks for too much
    rpm: tuple[np.ndarray, np.ndarray]  # engine speed at both ends
    slip_j: np.ndarray  # heat in the converter
    locked: np.ndarray


class AutomaticModel(RouteModel):
    """Route graph whose nodes are a speed and the gear the gearbox is in."""

    picks_gears = True

    def _set_gearbox(self) -> None:
        self.clutch_torque_limit = float("inf")
        self.launch_rpms = ()
        self.converter = Converter(self.vehicle.drivetrain, self.curve)
        peak = self.vehicle.engine.peak_power
        self.rated_rpm = (
            peak.rpm
            if peak
            else max(self.curve.points, key=lambda p: p.torque_nm * p.rpm).rpm
        )

    def _starting_gear(self) -> int:
        speed = self.settings.start_speed_mps
        top = len(self.rpm_factors)
        return int(self._settle(np.array([top]), np.array([speed]), 0.0)[0])

    def _number_nodes(self) -> None:
        self.physical_nodes = self.gear_count * self.speed_count
        self.launch_nodes = self.layer_size = self.physical_nodes

    def _idle_flow(self, density: Numeric) -> Numeric:
        """Stopped in Drive, the engine pushes against the held converter."""
        idle = self.vehicle.engine.idle_rpm
        _, load = self.converter.creep(0.0, idle * RPM_TO_RAD_S)
        return self.engine.operate(idle, load + self._drag(0.0), density)[2]

    def _strongest_push(self) -> float:
        torque = self.curve.max_torque_nm * self.converter.multiplication[0]
        efficiency = self.vehicle.drivetrain.efficiency
        return torque * self.wheel_torque_ratios[0] * efficiency

    def _settle(
        self,
        gear: np.ndarray,
        speed: np.ndarray,
        pedal: Numeric,
        able: np.ndarray | None = None,
    ) -> np.ndarray:
        """The gear the shift map picks, coming from ``gear``.

        ``able`` tells by gear and element which gears can deliver the force.
        The gearbox drops from one that cannot, as in a kickdown.
        """
        factors = np.array(self.rpm_factors)
        rpm = speed * factors[:, None]
        each = np.arange(len(speed))
        up = np.interp(pedal, PEDAL, SHIFT_UP) * self.rated_rpm
        up = np.minimum(up, 0.97 * self.vehicle.engine.redline_rpm)
        down = np.interp(pedal, PEDAL, SHIFT_DOWN) * self.rated_rpm
        chosen = gear.copy()
        for _ in range(len(factors) - 1):
            chosen += (chosen < len(factors)) & (rpm[chosen - 1, each] >= up)
        stays = chosen == gear
        for _ in range(len(factors) - 1):
            lower = np.maximum(chosen - 2, 0)
            # A lower gear must not call for the next shift up at once.
            chosen -= (
                stays
                & (chosen > 1)
                & (rpm[chosen - 1, each] < down)
                & (rpm[lower, each] < up)
            )
        if able is not None:
            for _ in range(len(factors) - 1):
                weak = ~able[chosen - 1, each] & (chosen > 1)
                lower = np.maximum(chosen - 2, 0)
                chosen -= weak & (rpm[lower, each] <= self.vehicle.engine.redline_rpm)
        return chosen

    def _pedal(self, force: Numeric, speed: Numeric) -> Numeric:
        """Accelerator position, which follows the power asked for."""
        limit = self.curve.max_power_w * self.vehicle.drivetrain.efficiency
        share = np.clip(force * speed / limit, 0, 1)
        return np.where(
            force > 0, PEDAL_AT_NO_LOAD + (1 - PEDAL_AT_NO_LOAD) * share, 0.0
        )

    def _force(
        self, road: dict[str, Any], v0: Numeric, v1: Numeric
    ) -> tuple[Numeric, Numeric, Numeric]:
        """Mean speed, acceleration and the push the road asks for."""
        mean = (v0 + v1) / 2
        acceleration = (v1**2 - v0**2) / (2 * road["length"])
        air = mean + road["headwind"]
        force = (
            self.inertial_mass * acceleration
            + road["resist"]
            + road["drag"] * air * abs(air)
        )
        return mean, acceleration, force

    def _ride(
        self,
        road: dict[str, Any],
        v0: Numeric,
        v1: Numeric,
        gear: int | np.ndarray,
        *,
        closed=False,
    ) -> Ride:
        """Ride intervals in a gear, meeting the road's demand.

        ``closed`` keeps the throttle closed instead, whatever the demand. The
        brakes cover the remainder, so a negative brake marks an infeasible pair.
        """
        engine = self.vehicle.engine
        efficiency = self.vehicle.drivetrain.efficiency
        mean, acceleration, force = self._force(road, v0, v1)
        duration = road["length"] / np.maximum(mean, 1e-9)
        ratio, factor = self.mode_ratio[gear], self.mode_factor[gear]
        input_rpm = mean * factor
        drag = self._drag(input_rpm)
        demand = force / ratio * np.where(force >= 0, 1 / efficiency, efficiency) + drag
        if closed:
            demand = np.full(np.shape(demand), -1e9)

        # Through the fluid, the engine turns faster than the gearbox.
        idle = engine.idle_rpm * RPM_TO_RAD_S
        speeds = [v * factor * RPM_TO_RAD_S for v in (mean, v0, v1)]
        creep, creep_load = self.converter.creep(speeds[0], idle)
        torque = np.maximum(demand, creep)
        pulling = demand > creep
        middle, load_torque = self.converter.drive(speeds[0], torque)
        first, last = (self.converter.drive(s, torque)[0] for s in speeds[1:])
        first = np.where(np.asarray(v0) <= STOP_SPEED, idle, first)
        middle, first, last = (
            np.where(pulling, np.maximum(s, idle), idle) for s in (middle, first, last)
        )
        load_torque = np.where(pulling, load_torque, creep_load)
        inertia = engine.crank_inertia_kg_m2
        load_torque = load_torque + inertia * (last - first) / duration

        # Locked, both turn together.
        gearbox = self.vehicle.drivetrain
        locked = (np.asarray(gear) > 1) & (v0 * factor >= gearbox.lockup_rpm)
        spin_up = inertia * ratio * acceleration
        shaft_demand = np.where(locked, demand + spin_up, load_torque)
        rpm = np.where(
            locked, np.maximum(input_rpm, engine.idle_rpm), middle / RPM_TO_RAD_S
        )
        ends = tuple(
            np.where(locked, np.maximum(v * factor, engine.idle_rpm), s / RPM_TO_RAD_S)
            for v, s in ((v0, first), (v1, last))
        )
        shaft, load, flow = self.engine.operate(rpm, shaft_demand, road["density"])
        governor = np.clip((engine.redline_rpm - rpm) / 150, 0, 1)
        full = self.engine.torque(1.0, rpm, road["density"]) * governor
        delivered = np.where(locked, shaft - spin_up, torque) - drag
        drive = delivered * ratio
        drive = drive * np.where(delivered >= 0, efficiency, 1 / efficiency)
        slip = load_torque * middle - torque * speeds[0]
        return Ride(
            duration,
            flow * road["burn"] * duration,
            load,
            drive - force,
            drive,
            full - shaft_demand,
            ends,
            np.where(locked, 0.0, np.maximum(slip, 0) * duration),
            locked,
        )

    def _engine_cost(self, ride: Ride, brake_capacity: Numeric) -> Numeric:
        """Fuel, hard braking and high engine speed, in score units."""
        return (
            self.fuel_weight * ride.fuel / self.fuel_scale
            + self.brake_cost(np.maximum(0, ride.brake), brake_capacity, ride.duration)
            + self.rev_cost(*ride.rpm, ride.duration)
        )

    def _ride_cost(
        self, road: dict[str, Any], v0: Numeric, v1: Numeric, ride: Ride
    ) -> Numeric:
        band = (road["lower"], road["target"], road["upper"])
        tracking = np.where(
            road["banded"], self.tracking_cost(v0, v1, ride.duration, band), 0.0
        )
        cost = (tracking + self.time_weight * ride.duration) / self.time_scale
        cost = cost + self._engine_cost(ride, road["brake_capacity"])
        if np.any(road["curvature"]):
            _, fraction = self.corner_load(v0, v1, road["curvature"], road["grip"])
            cost += self._corner_cost(fraction, ride.duration)
        return cost

    def _segment(
        self,
        length: float,
        loads: Loads,
        headwind: float,
        band: tuple | None,
        ends_route: bool,
        stop_at_end: bool,
        wait: Wait | None,
        curvature: float,
        grip_scale: float,
        burn: float,
        pairs: SpeedPairs,
        *,
        starting: bool,
    ) -> Edges:
        """Edges of one interval between some pairs of speeds."""
        moves = self._moves(
            length,
            loads,
            headwind,
            band,
            ends_route,
            stop_at_end,
            wait,
            curvature,
            grip_scale,
            pairs,
        )
        keep = moves.allowed & ((moves.force <= 0) | (moves.front >= 0))
        if self.settings.launch_max_accel_mps2 is not None:
            launching = moves.v0 * self.rpm_factors[0] < self.vehicle.engine.idle_rpm
            keep &= ~launching | (
                moves.acceleration <= self.settings.launch_max_accel_mps2
            )
        k = np.flatnonzero(keep)
        v0, v1, rows, cols = (
            values[k] for values in (moves.v0, moves.v1, moves.rows, moves.cols)
        )
        road = {
            "length": length,
            "headwind": headwind,
            "density": loads.density,
            "burn": burn,
            "resist": loads.grade_n + loads.rolling_n,
            "drag": 0.5 * loads.density * self.vehicle.chassis.drag_area_m2,
        }
        gears = np.arange(1, self.gear_count + 1)[:, None]
        ride = self._ride(road, v0, v1, gears)
        able = (
            (ride.spare >= -1e-6)
            & (ride.drive <= np.minimum(moves.traction, moves.capacity)[k] + 1e-6)
            & (v1 * np.array(self.rpm_factors)[:, None] <= self._redline())
        )
        possible = (
            able
            & (ride.brake >= -1e-6 * self.inertial_mass)
            & (ride.brake <= moves.brake_capacity + 1e-9)
        )
        cost = moves.base_cost[k] + self._engine_cost(ride, moves.brake_capacity)
        pedal = self._pedal(moves.force[k], (v0 + v1) / 2)
        blocks = []
        for prior in range(1, self.gear_count + 1):
            gear = self._settle(np.full(len(v0), prior), v0, pedal, able)
            held = np.flatnonzero(possible[gear - 1, np.arange(len(v0))])
            gear = gear[held]
            pick = gear - 1, held
            blocks.append(
                Edges(
                    self._node(prior, rows[held]),
                    self._node(gear, cols[held]),
                    cost[pick],
                    ride.duration[held],
                    ride.fuel[pick],
                    ride.load[pick],
                    np.maximum(0, ride.brake[pick]),
                    ride.drive[pick],
                    np.ones(len(held)),
                )
            )
        return self._after_wait(join_edges(blocks), wait)

    def _redline(self) -> float:
        # A shift lands at the end of its interval, so allow a small overshoot.
        return 1.02 * self.vehicle.engine.redline_rpm

    def _free_end(
        self, road: dict[str, Any], v0: np.ndarray, gear: np.ndarray, pull: bool
    ) -> np.ndarray:
        """End speed at full throttle or, without ``pull``, with it closed.

        Secant steps on the acceleration, which the balance is almost linear
        in. The result is nudged down so the brakes or a little less throttle
        take up the residual.
        """
        length = road["length"]

        def end(acceleration: np.ndarray) -> np.ndarray:
            return np.sqrt(np.maximum(v0**2 + 2 * length * acceleration, 0))

        def residual(acceleration: np.ndarray) -> np.ndarray:
            ride = self._ride(road, v0, end(acceleration), gear, closed=not pull)
            return ride.spare if pull else ride.brake

        limit = 1e-5 if pull else 1e-6 * self.inertial_mass * G
        acceleration, here = np.zeros_like(v0), residual(np.zeros_like(v0))
        trial = np.full_like(v0, 1e-5)
        for _ in range(9):
            before, last = here, acceleration
            acceleration, here = trial, residual(trial)
            converged = abs(here) <= limit
            exact = abs(here) <= 1e-4 * limit
            moved = acceleration - last
            slope = np.divide(
                here - before, moved, out=np.zeros_like(v0), where=moved != 0
            )
            change = np.divide(here, slope, out=np.zeros_like(v0), where=slope < 0)
            trial = np.where(
                exact, acceleration, np.clip(acceleration - change, -10, 10)
            )
            if np.array_equal(trial, acceleration):
                break
        speed = end(acceleration)
        return np.where(converged & (speed > 1e-6), speed - 1e-7, np.nan)

    def _shift_edges(self, *_: Any) -> list[Edges]:
        """A shift here keeps the drive, so it needs no time of its own."""
        return []

    def _held_edges(self, first: int, last: int, pull: bool) -> list[Edges]:
        """Closed or full throttle over several intervals, through the gears."""
        count, size = len(self.segments), self.layer_size
        # Skip the gears that would shift at once: the next interval starts
        # from the one they lead to.
        rpm = self.speeds * np.array(self.rpm_factors)[:, None]
        settled = rpm <= self._redline()
        settled[1:] &= rpm[1:] >= SHIFT_DOWN[0] * self.rated_rpm
        prior, column = np.nonzero(settled & (self.speeds >= 1))
        offset, chosen = np.nonzero(self.allowed[first:last, column])
        start, prior, column = first + offset, prior[chosen] + 1, column[chosen]
        gear, speed = prior, self.speeds[column]
        totals = np.zeros((3, len(start)))  # time, fuel, cost
        possible_stop = np.zeros(count + 1, dtype=bool)
        possible_stop[list(self.signal_stations)] = True
        boundary = possible_stop.copy()
        boundary[list(self.signal_reveals)] = True
        factors = self.mode_factor
        blocks = []
        for k in range(min(GLIDE_SEGMENTS, count)):
            if not len(start):
                break
            index = start + k
            road = self._road_arrays(index)
            gear = self._settle(gear, speed, float(pull))
            natural = self._free_end(road, speed, gear, pull)
            if k:
                below = np.searchsorted(self.speeds, np.nan_to_num(natural) + 1e-9) - 1
                for target in (below,) if pull else (below, below + 1):
                    target = np.clip(target, 0, self.speed_count - 1)
                    landing = self.speeds[target]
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
                    keep = np.isfinite(natural) & finish
                    keep &= self.allowed[index + 1, target]
                    keep &= landing * factors[gear] <= self._redline()
                    # A pull that gains nothing is a cruise.
                    keep &= (target > column) | (not pull)
                    j = np.flatnonzero(keep)
                    road_j = {key: values[j] for key, values in road.items()}
                    ride = self._ride(road_j, speed[j], landing[j], gear[j])
                    good = (
                        (ride.spare >= -1e-6)
                        & (ride.brake >= -1e-6 * self.inertial_mass)
                        & (ride.brake <= road_j["brake_capacity"] + 1e-9)
                        & (totals[0][j] + ride.duration <= self.edge_time_limit_s)
                        & self._glide_drive_allowed(
                            index[j],
                            speed[j],
                            landing[j],
                            gear[j],
                            ride.drive,
                            ride.brake,
                        )
                    )
                    cost = self._ride_cost(road_j, speed[j], landing[j], ride)
                    j = j[good]
                    zeros = np.zeros(len(j))
                    blocks.append(
                        Edges(
                            self._node(prior[j], column[j]) + start[j] * size,
                            self._node(gear[j], target[j]) + (index[j] + 1) * size,
                            totals[2][j] + cost[good],
                            totals[0][j] + ride.duration[good],
                            totals[1][j] + ride.fuel[good],
                            zeros + pull,
                            zeros,
                            zeros,
                            zeros + k + 1,
                        )
                    )
            alive = np.flatnonzero(
                (index + 1 < count)
                & ~self.road["ends"][index]
                & ~boundary[index + 1]
                & (np.nan_to_num(natural) >= 1)
                & (np.nan_to_num(natural) * factors[gear] <= self._redline())
            )
            if not len(alive):
                break
            index, speed, natural, gear = (
                values[alive] for values in (index, speed, natural, gear)
            )
            road = {key: values[alive] for key, values in road.items()}
            ride = self._ride(road, speed, natural, gear, closed=not pull)
            keep = self._glide_drive_allowed(
                index, speed, natural, gear, ride.drive, ride.brake
            )
            cost = self._ride_cost(road, speed, natural, ride)
            totals = totals[:, alive] + np.array([ride.duration, ride.fuel, cost])
            totals = totals[:, keep]
            start, prior, column = (
                values[alive][keep] for values in (start, prior, column)
            )
            gear, speed = gear[keep], natural[keep]
        return blocks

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
    ) -> list[PlanRow]:
        """Rows of an edge over several intervals, recomputed as in the build."""
        rows = []
        speed, current = np.array([v0]), np.array([previous_gear])
        for k in range(span):
            final = k == span - 1
            road = self._road_arrays(np.array([start + k]))
            before = int(current[0])
            current = self._settle(current, speed, float(pull))
            end = (
                np.array([v1]) if final else self._free_end(road, speed, current, pull)
            )
            ride = self._ride(road, speed, end, current, closed=not (final or pull))
            rows.append(
                PlanRow(
                    start + k,
                    float(speed[0]),
                    float(end[0]),
                    before,
                    int(current[0]),
                    float(ride.duration[0]),
                    float(ride.fuel[0]),
                    float(ride.load[0]),
                    max(0.0, float(ride.brake[0])),
                    float(ride.drive[0]),
                )
            )
            speed = end
        return rows

    def trace(self, row: PlanRow, duration: float, density: float) -> EngineTrace:
        road = self._road_arrays(np.array([row.index]))
        ends = np.array([row.v0]), np.array([row.v1])
        ride = self._ride(road, *ends, np.array([row.gear]))
        first, last = (float(rpm[0]) for rpm in ride.rpm)
        locked = bool(ride.locked[0])
        return EngineTrace(
            gear=row.gear,
            clutch=locked,
            shifting=False,
            rpm=(first + last) / 2,
            points=[(0.0, first, locked), (duration, last, locked)],
            shifts=[] if row.gear == row.previous_gear else [(0.0, row.gear)],
            slip_s=0.0 if locked else duration,
            slip_j=float(ride.slip_j[0]),
        )
