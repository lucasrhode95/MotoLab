"""Vehicles whose driver works a clutch and picks the gears."""

from collections.abc import Iterator
from dataclasses import replace

import numpy as np

from ..units import RPM_TO_RAD_S, Numeric
from .edges import Edges, EngineTrace, PlanRow, ShiftPhase
from .manual_edges import (
    Launch,
    held_edges,
    segment,
    shift_edges,
)
from .manual_motion import (
    Clutch,
    Stroke,
    engagement,
    natural_end,
    pulled_end,
    spin_up,
    stroke,
    through_shift,
)
from .motion import STOP_SPEED
from .route_model import RouteModel


class ManualModel(RouteModel):
    """Route graph whose nodes are a speed, a gear and whether the clutch is in.

    Shifts step through the gearbox and each click takes time.
    """

    def _set_gearbox(self) -> tuple[float, float]:
        """Clutch limits and the engine speeds a standing start may hold."""
        engine, gearbox = self.vehicle.engine, self.vehicle.drivetrain
        self.clutch = Clutch(
            float(gearbox.shift_time_s),
            float(gearbox.click_time_s),
            float(gearbox.clutch_engage_s),
            float(gearbox.clutch_sync_max_s),
        )
        idle = engine.idle_rpm
        peak_rpm = max(self.curve.points, key=lambda point: point.torque_nm).rpm
        cap = max(idle, min(engine.redline_rpm * 0.92, max(1.2 * idle, peak_rpm)))
        options = {cap, *(min(idle * ratio, cap) for ratio in (1.2, 1.5, 2, 3))}
        self.launch_rpms = tuple(sorted(options))
        limit = gearbox.clutch_capacity_nm
        return limit, limit * self.wheel_torque_ratios[0] * gearbox.efficiency

    def _starting_gear(self) -> int:
        limit = 0.8 * self.vehicle.engine.redline_rpm
        speed = self.settings.start_speed_mps
        fitting = (i for i, f in enumerate(self.rpm_factors, 1) if speed * f <= limit)
        return next(fitting, len(self.ratios))

    def _number_nodes(self) -> None:
        """Lay out one station: gears, declutched gears, glides and launches."""
        self.physical_nodes = 2 * self.gear_count * self.speed_count
        self.launch_nodes = self.physical_nodes + self.gear_count * self.speed_count
        self.layer_size = self.launch_nodes + len(self.launch_rpms) * self.speed_count
        rpms = np.array(self.launch_rpms, dtype=float)
        release = self.settings.launch_release_time_s
        gains = rpms / self.rpm_factors[0] - self.settings.start_speed_mps
        self.launch = Launch(
            rpms, np.full(len(rpms), np.inf) if release is None else gains / release
        )

    def _idle_flow(self, density: Numeric) -> np.ndarray:
        """Fuel flow with the vehicle stopped and the engine running."""
        return self.engine.idle_fuel(density)

    def launch_option(self, mode: int) -> int | None:
        return mode - self.gear_count - 1 if mode > self.gear_count else None

    def selected_gear(self, mode: int) -> int:
        return 1 if mode > self.gear_count else abs(mode)

    def _state_changes(
        self, index: int, nodes: np.ndarray
    ) -> Iterator[tuple[np.ndarray, np.ndarray]]:
        stopped = int(np.argmin(abs(self.speeds - STOP_SPEED)))
        starting = self.settings.start_speed_mps * self.rpm_factors[0]
        leaving = nodes[:0]
        if index in self.waits or index in self.signal_stations:
            leaving = nodes[nodes % self.speed_count == stopped]
        elif index == 0 and starting < self.vehicle.engine.idle_rpm:
            leaving = nodes
        if len(leaving):
            options = len(self.launch_rpms)
            tails = np.repeat(leaving, options)
            choices = np.tile(np.arange(options), len(leaving))
            columns = tails % self.speed_count
            yield tails, self.launch_nodes + choices * self.speed_count + columns
        # Share each unpowered edge between coupled and already-open
        # sources. The auxiliary node only has outgoing coast edges.
        states = self.gear_count * self.speed_count
        yield nodes, self.physical_nodes + nodes % states

    def _segment(
        self, index: int, rows: np.ndarray, columns: np.ndarray, starting: bool
    ) -> Edges:
        parts = self.machine, self.clutch, self.launch, self.road, self.grid
        return segment(*parts, index, rows, columns, starting)

    def _held_edges(self, first: int, last: int) -> list[Edges]:
        parts = self.machine, self.clutch, self.road, self.grid
        return [
            held_edges(*parts, first, last, False),
            held_edges(*parts, first, last, True),
            shift_edges(*parts, first, last),
        ]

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
        rows, speed, mode = [], v0, max(0, gear)
        for index in range(start, start + span):
            final = index == start + span - 1
            if final:
                end = v1
            elif pull:
                end = pulled_end(self.machine, self.road, index, speed, mode, 0.0, 0.0)
            else:
                end = natural_end(self.machine, self.road, index, speed, mode)
            done = self._stroke(index, speed, end, mode, not (final or pull))
            rows.append(
                PlanRow(
                    index,
                    speed,
                    end,
                    gear if rows else previous_gear,
                    gear,
                    done.duration,
                    done.fuel,
                    done.load,
                    max(0.0, done.brake),
                    done.drive,
                )
            )
            speed = end
        return rows

    def _stroke(
        self,
        index: int,
        v0: float,
        v1: float,
        mode: int,
        closed=False,
        gap=0.0,
        work=0.0,
    ) -> Stroke:
        return stroke(self.machine, self.road, index, v0, v1, mode, closed, gap, work)

    def _engagement(
        self, gear: int, speed: float, prior: int
    ) -> tuple[float, float, float, float]:
        return engagement(self.machine, self.clutch, gear, speed, prior)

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
        _, work, heat, sync = self._engagement(gear, v1, 0)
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
                drive = -work / self.road.length[row.index]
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
        """Rows of an edge from ``shift_edges``, recomputed as in the build."""
        delay, work, heat, sync = self._engagement(gear, v0, prior)
        click = self.vehicle.drivetrain.shift_time_s
        speed, gap, elapsed = v0, delay, 0.0
        selected, previous = prior, prior
        for index in range(start, start + span):
            closed, end, _ = through_shift(
                self.machine, self.road, index, speed, gear, gap, work
            )
            if index == start + span - 1:
                end = v1
            done = (
                self._stroke(index, speed, end, gear, gap=gap, work=work)
                if closed
                else self._stroke(index, speed, end, 0)
            )
            seconds, left = done.duration, gap
            phase = None
            if left > 0:
                open_s = min(left, seconds)
                clicking = elapsed < click <= elapsed + open_s
                if clicking:
                    selected = gear
                landing_rpm = speed * self.rpm_factors[gear - 1]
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
                index,
                speed,
                end,
                previous,
                mode,
                seconds,
                done.fuel,
                done.load,
                max(0.0, done.brake),
                done.drive,
                phase,
            )
            previous, elapsed = mode, elapsed + seconds
            gap = 0.0 if closed else gap - seconds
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
            delay, _ = spin_up(self.machine, launch_rpm, density)
        if open_shift and clutch:
            delay = phase.locks_at_s
        elif clutch and not launch and mode != previous_mode:
            prior = max(0, previous_mode)
            delay, _, heat, sync_time = self._engagement(gear, v0, prior)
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
            torque = (
                row.drive_n / (self.wheel_torque_ratios[0] * gearbox.efficiency)
                + gearbox.drag_nm
            )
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
