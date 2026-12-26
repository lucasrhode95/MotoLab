"""Vehicles whose driver works a clutch and picks the gears."""

from collections.abc import Iterator
from dataclasses import replace
from typing import Any

import numpy as np

from ..units import RPM_TO_RAD_S
from .edges import (
    Edges,
    EngineTrace,
    Interval,
    Moves,
    PlanRow,
    ShiftPhase,
    SpeedPairs,
    join_edges,
)
from .manual_motion import ManualMotion
from .route_model import GLIDE_SEGMENTS, STOP_SPEED

MIN_ENGAGED_S = 0.35  # drive left in an interval that holds a whole gear shift


class ManualModel(ManualMotion):
    """Route graph whose nodes are a speed, a gear and whether the clutch is in.

    Shifts step through the gearbox and each click takes time.
    """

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

    def _state_changes(
        self, index: int, nodes: np.ndarray
    ) -> Iterator[tuple[np.ndarray, np.ndarray]]:
        stopped = int(np.argmin(abs(self.speeds - STOP_SPEED)))
        starting = self.settings.start_speed_mps * self.rpm_factors[0]
        launching = nodes[:0]
        if index in self.waits or index in self.signal_stations:
            launching = nodes[nodes % self.speed_count == stopped]
        elif index == 0 and starting < self.vehicle.engine.idle_rpm:
            launching = nodes
        if len(launching):
            options = len(self.launch_rpms)
            tails = np.repeat(launching, options)
            choices = np.tile(np.arange(options), len(launching))
            yield tails, self._launch_node(choices, tails % self.speed_count)
        # Share each unpowered edge between coupled and already-open
        # sources. The auxiliary node only has outgoing coast edges.
        states = self.gear_count * self.speed_count
        yield nodes, self.physical_nodes + nodes % states

    def _segment(
        self, interval: Interval, pairs: SpeedPairs, *, starting: bool
    ) -> Edges:
        moves = self._moves(interval, pairs)
        blocks = [
            *self._coast_edges(interval, moves),
            *(
                edges
                for gear in range(1, self.gear_count + 1)
                for edges in self._drive_edges(interval, moves, gear)
            ),
            *self._launch_edges(interval, moves, starting),
        ]
        return self._after_wait(join_edges(blocks), interval.wait)

    def _coast_edges(self, interval: Interval, moves: Moves) -> Iterator[Edges]:
        """Roll or brake with the clutch open, changing any number of gears."""
        k = np.flatnonzero(moves.allowed & (moves.force <= 0))
        rows, cols = moves.rows[k], moves.cols[k]
        duration, brake = moves.duration[k], -moves.force[k]
        fuel = float(self._idle_flow(interval.loads.density)) * interval.burn * duration
        rolling = (
            moves.base_cost[k]
            + self.score.fuel_cost(fuel)
            + self.score.brake_cost(brake, moves.brake_capacity, duration)
        )
        for gear in range(1, self.gear_count + 1):
            for prior in range(1, self.gear_count + 1):
                clicks = abs(gear - prior)
                keep = duration >= clicks * self.vehicle.drivetrain.click_time_s
                zeros = np.zeros(int(keep.sum()))
                yield Edges(
                    self._coast_node(prior, rows[keep]),
                    self._node(-gear, cols[keep]),
                    rolling[keep] + clicks * self.score.shift_cost,
                    duration[keep],
                    fuel[keep],
                    zeros,
                    brake[keep],
                    zeros,
                    zeros + 1,
                )

    def _drive_edges(
        self, interval: Interval, moves: Moves, gear: int
    ) -> Iterator[Edges]:
        """End the interval in ``gear``, from the same one, a shift or a glide."""
        v0, v1, duration, force = moves.v0, moves.v1, moves.duration, moves.force
        length, burn = interval.length_m, interval.burn
        density = interval.loads.density
        engine, efficiency = self.vehicle.engine, self.vehicle.drivetrain.efficiency
        idle_flow = float(self._idle_flow(density)) * burn
        ratio = self.wheel_torque_ratios[gear - 1]
        factor = self.rpm_factors[gear - 1]
        rpm = (v0 + v1) / 2 * factor
        usable_rpm = (
            (v0 * factor <= engine.redline_rpm)
            & (v1 * factor <= engine.redline_rpm)
            & ((v0 * factor >= engine.idle_rpm) | (force <= 0))
            & ((rpm >= 1.15 * engine.idle_rpm) | (force <= 0) | (gear == 1))
        )
        if not usable_rpm.any():
            return
        crank_torque = self.crank_inertia * ratio * moves.acceleration
        crank_torque = crank_torque + self._drag(rpm)
        full = self.engine.torque(1.0, rpm, density) * self._governor(rpm)
        neighbours = [g for g in (gear - 1, gear + 1) if 1 <= g <= self.gear_count]
        for prior in [gear, -gear, *neighbours]:
            shifting = prior > 0 and prior != gear
            delay = work = np.zeros(len(v0))
            if prior != gear:
                delay, work, _, _ = self.engagement(
                    gear, v0, prior if shifting else None
                )
                delay, work = np.broadcast_to(delay, v0.shape), work
            engaged = np.maximum(0, duration - delay)
            share = np.divide(
                engaged, duration, out=np.zeros_like(duration), where=duration > 0
            )
            valid = moves.allowed & usable_rpm & (engaged > 0)
            if shifting:
                # Leave a complete engagement interval before another
                # spatial control boundary, especially near a standing start.
                valid &= v0 * factor >= 1.15 * engine.idle_rpm
                valid &= engaged >= MIN_ENGAGED_S
            required = np.divide(
                force + work / length, share, out=np.zeros_like(force), where=share > 0
            )
            demand = (
                required / ratio * np.where(required >= 0, 1 / efficiency, efficiency)
                + crank_torque
            )
            valid &= (
                (required <= moves.traction)
                & ((required <= 0) | (moves.front >= 0))
                & (np.abs(demand - crank_torque) <= self.clutch_torque_limit)
                & (demand <= full + 1e-9)
            )
            k = np.flatnonzero(valid)
            if not len(k):
                continue
            shaft, load, flow = self.engine.operate(rpm[k], demand[k], density)
            flow = flow * burn
            wheel = shaft - crank_torque[k]
            drive = wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency)
            net_drive = drive * share[k] - work[k] / length
            brakes = np.maximum(0, net_drive - force[k])
            keep = (
                (brakes <= moves.brake_capacity + 1e-9)
                & (drive <= moves.traction[k] + 1e-9)
                & (abs(drive) <= moves.capacity[k] + 1e-9)
                & (np.abs(wheel) <= self.clutch_torque_limit + 1e-9)
                & ((drive <= 0) | (moves.front[k] >= 0))
            )
            if prior < 0:
                # Braking through re-engagement matches braking declutched
                # and engaging in the next interval, so omit it to bound the graph.
                keep &= brakes <= 1e-9
            fuel = flow * engaged[k] + idle_flow * np.minimum(duration[k], delay[k])
            tip_cost = 0.0
            if prior != gear:
                # The throttle was closed for the shift or the glide.
                tip_cost, extra = self.score.tip_in(
                    np.maximum(v0[k] * factor, engine.idle_rpm), load, flow, engaged[k]
                )
                fuel = fuel + extra
            costs = (
                moves.base_cost[k]
                + self.score.fuel_cost(fuel)
                + self.score.brake_cost(brakes, moves.brake_capacity, duration[k])
                + self.score.rev_cost(v0[k] * factor, v1[k] * factor, duration[k])
                + self.score.lug_cost(rpm[k], load, engaged[k])
                + tip_cost
            )
            if shifting:
                costs = costs + self.score.shift_cost
            elif prior < 0:
                costs = costs + self.score.clutch_cost
            yield Edges(
                self._node(prior, moves.rows[k][keep]),
                self._node(gear, moves.cols[k][keep]),
                costs[keep],
                duration[k][keep],
                fuel[keep],
                load[keep],
                brakes[keep],
                net_drive[keep],
                np.ones(int(keep.sum())),
            )

    def _launch_edges(
        self, interval: Interval, moves: Moves, starting: bool
    ) -> Iterator[Edges]:
        """Hold the selected launch RPM until wheel and crank speeds match."""
        v0, v1, rows, cols = moves.v0, moves.v1, moves.rows, moves.cols
        acceleration, force, duration = moves.acceleration, moves.force, moves.duration
        density, burn = interval.loads.density, interval.burn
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
            moves.allowed
            & moving
            & (moves.front >= 0)
            & (force <= moves.traction)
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
            flow, locked_flow = flow * burn, locked_flow * burn
            elapsed, fuel = travel.copy(), flow * slip + locked_flow * (travel - slip)
            # The throttle opens once, as the launch leaves rest.
            opening = np.where(starting | (start <= STOP_SPEED + 1e-9), load, 0.0)
            tip_cost, extra = self.score.tip_in(rpm, opening, flow, travel)
            fuel += extra
            tracking = self.score.tracking_cost(start, end, travel, interval.band)
            if starting:
                rev_time, rev_fuel = self.spin_up(rpm, density)
                elapsed += rev_time
                fuel += rev_fuel * burn
                tracking += self.score.tracking_cost(
                    start, start, rev_time, interval.band
                )
            costs = (
                self.score.time_cost(elapsed, tracking)
                + self.score.fuel_cost(fuel)
                + self.score.rev_cost(rpm, np.maximum(rpm, end * factor), travel)
                + self.score.lug_cost(rpm, load, slip)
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

    def _held_edges(self, first: int, last: int, pull: bool) -> list[Edges]:
        """Glides or, with ``pull``, full-throttle runs. See ``all_glides``."""
        engine = self.vehicle.engine
        count, size = len(self.intervals), self.layer_size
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

    def _shift_edges(self, first: int, last: int) -> list[Edges]:
        """Shifts to the next gear up or down that outlast their first interval.

        The vehicle rolls until the clutch closes, then drives to any speed on
        the grid by the end of that interval or, after full throttle, the next.
        """
        engine = self.vehicle.engine
        count, size = len(self.intervals), self.layer_size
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
        totals[2] = self.score.shift_cost
        boundary = np.zeros(count + 1, dtype=bool)
        boundary[[*self.signal_stations, *self.signal_reveals]] = True
        blocks = []
        for k in range(min(GLIDE_SEGMENTS, count)):
            if not len(start):
                break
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
                    + int(changing) * self.score.shift_cost
                    + self.score.clutch_cost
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
        """Rows of an edge over several intervals, recomputed as in the build.

        A negative ``span`` marks a glide that ends by engaging a gear.
        """
        if span < 0:
            return self.expand_shift(start, -span, v0, v1, previous_gear, gear)
        if 0 < gear != previous_gear > 0:
            return self.expand_gear_shift(start, span, v0, v1, previous_gear, gear)
        return self.expand_glide(start, span, v0, v1, previous_gear, gear, pull)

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

    def trace(self, row: PlanRow, duration: float, density: float) -> EngineTrace:
        """The engine over a plan's interval of ``duration`` seconds in motion."""
        gearbox, idle = self.vehicle.drivetrain, self.vehicle.engine.idle_rpm
        v0, v1, phase = row.v0, row.v1, row.phase
        previous_mode, mode = row.previous_gear, row.gear
        open_shift = phase is not None and phase.crank_rpm is not None
        # The clutch may close partway through a shift, or only as it ends.
        clutch = mode > 0 and (
            phase is None
            or phase.locks_at_s is not None
            and phase.locks_at_s < duration
        )
        gear = self.selected_gear(mode)
        previous_gear = self.selected_gear(previous_mode)
        clicks = abs(gear - previous_gear)
        click_time = gearbox.shift_time_s if clutch else gearbox.click_time_s
        if phase and phase.click_at_s is not None:
            click_time = phase.click_at_s
        if (clutch and clicks > 1) or clicks * click_time > duration:
            raise RuntimeError(
                "The selected route plan has an infeasible sequential gear change."
            )
        factor = self.rpm_factors[gear - 1]
        rpm = max(idle, (v0 + v1) / 2 * factor) if clutch else idle
        if open_shift and not clutch:
            rpm = sum(phase.crank_rpm) / 2
        option = self.launch_option(previous_mode)
        launch_rpm = None if option is None else self.launch_rpms[option]
        launch = launch_rpm is not None
        delay = slipping = 0.0
        sync_time = phase.sync_s if phase else 0.0
        heat = phase.heat_j if phase else 0.0
        if launch and row.index == 0 and self.settings.start_speed_mps == 0:
            delay, _ = self.spin_up(launch_rpm, density)
        if open_shift and clutch:
            delay = phase.locks_at_s
        elif clutch and not launch and mode != previous_mode:
            prior = previous_mode if previous_mode > 0 else None
            delay, _, heat, sync_time = map(float, self.engagement(gear, v0, prior))
        hold = delay if launch else 0.0
        acceleration = (v1 - v0) / (duration - hold)
        lock_time = delay
        if launch:
            lock_speed = launch_rpm / factor
            lock_time = (
                delay + (lock_speed - v0) / acceleration
                if v1 >= lock_speed
                else float("inf")
            )
            slipping = max(0, min(duration, lock_time) - delay)
            torque = row.drive_n / (
                self.wheel_torque_ratios[0] * gearbox.efficiency
            ) + self._drag(0.0)
            slip_rpm = launch_rpm - (v0 * factor + min(launch_rpm, v1 * factor)) / 2
            heat += torque * max(0, slip_rpm) * RPM_TO_RAD_S * slipping
            rpm = max(rpm, launch_rpm)

        def engine_rpm(offset: float) -> float:
            if not clutch:
                return phase.crank_rpm[1] if open_shift else idle
            speed = v0 + acceleration * max(0, offset - hold)
            return max(launch_rpm if launch else idle, speed * factor)

        points = []
        if open_shift:
            points.append((0.0, phase.crank_rpm[0], False))
        elif delay:
            free_start = (
                max(idle, v0 * self.rpm_factors[previous_mode - 1])
                if previous_mode > 0 and not launch
                else idle
            )
            points.append((0.0, free_start, False))
        if clutch or not open_shift:
            points.append((delay, engine_rpm(delay), clutch and delay >= lock_time))
        if delay < lock_time < duration:
            points.append((lock_time, engine_rpm(lock_time), True))
        points.append(
            (duration, engine_rpm(duration), clutch and duration >= lock_time)
        )
        if phase and phase.locks_at_s == duration:
            points.append((duration, v1 * factor, True))
        direction = 1 if gear > previous_gear else -1
        return EngineTrace(
            gear=gear,
            clutch=clutch,
            shifting=open_shift and not clutch,
            rpm=rpm,
            points=points,
            shifts=[
                (click * click_time, previous_gear + direction * click)
                for click in range(1, clicks + 1)
            ],
            slip_s=min(duration, sync_time + slipping),
            slip_j=heat,
            hold_s=hold,
            launch_rpm=launch_rpm,
        )
