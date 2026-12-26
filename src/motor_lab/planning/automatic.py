"""Cars that pick their own gears, with a torque converter instead of a clutch.

The driver controls only the throttle and the brakes. The gearbox follows a shift
map, so each speed change leads to exactly one gear.
"""

import numpy as np

from ..physics.torque_curve import TorqueCurve, rated_rpm
from ..units import RPM_TO_RAD_S, Numeric
from ..vehicles import Vehicle
from .automatic_motion import (
    Gearbox,
    creep,
    free_end,
    held_edges,
    ride,
    segment,
    settle,
)
from .edges import Edges, EngineTrace, PlanRow
from .route_model import RouteModel


def gearbox_of(vehicle: Vehicle, curve: TorqueCurve) -> Gearbox:
    gearbox = vehicle.drivetrain
    ratios, gain, relative_speed = np.array(
        [(p.speed_ratio, p.gain_share, p.engine_speed) for p in gearbox.converter]
    ).T.copy()
    multiplication = 1 + (gearbox.stall_torque_ratio - 1) * gain
    # Held still at full throttle, the engine settles at the stall speed.
    stall = gearbox.stall_rpm * RPM_TO_RAD_S
    capacity = curve.at(gearbox.stall_rpm) / stall**2 / relative_speed**2
    engine_speed = 1 / np.sqrt(multiplication * capacity)
    pedals, up, down = np.array(
        [(point.pedal, point.up, point.down) for point in gearbox.shift_map]
    ).T.copy()
    rated = rated_rpm(vehicle.engine, curve)
    return Gearbox(
        speed_ratio=ratios,
        multiplication=multiplication,
        # The last measured point carries almost nothing; it fades to zero at 1.
        capacity_ratio=np.r_[ratios, 1],
        capacity=np.r_[capacity, 0],
        gearbox_speed=ratios * engine_speed,
        engine_speed=engine_speed,
        lockup_rpm=float(gearbox.lockup_rpm),
        lockup_from_gear=gearbox.lockup_from_gear,
        pedals=pedals,
        shift_up=up * rated,
        shift_down=down * rated,
        upshift_limit=gearbox.upshift_redline_share * vehicle.engine.redline_rpm,
        pedal_at_no_load=float(gearbox.pedal_at_no_load),
    )


class AutomaticModel(RouteModel):
    """Route graph whose nodes are a speed and the gear the gearbox is in."""

    picks_gears = True

    def _set_gearbox(self) -> tuple[float, float]:
        self.launch_rpms = ()
        self.gearbox = gearbox_of(self.vehicle, self.curve)
        self._able = np.ones(self.gear_count + 1, dtype=bool)
        torque = self.curve.max_torque_nm * self.gearbox.multiplication[0]
        push = torque * self.wheel_torque_ratios[0] * self.vehicle.drivetrain.efficiency
        return float("inf"), push

    def _starting_gear(self) -> int:
        speed = self.settings.start_speed_mps
        return settle(
            self.machine, self.gearbox, self.gear_count, speed, 0.0, self._able
        )

    def _number_nodes(self) -> None:
        self.physical_nodes = self.gear_count * self.speed_count
        self.launch_nodes = self.layer_size = self.physical_nodes

    def _idle_flow(self, density: Numeric) -> np.ndarray:
        """Stopped in Drive, the engine pushes against the held converter."""
        idle, drag = self.vehicle.engine.idle_rpm, self.vehicle.drivetrain.drag_nm
        _, load = creep(self.gearbox, 0.0, idle * RPM_TO_RAD_S)
        return self.engine.operate(idle, load + drag, density)[2]

    def _segment(
        self, index: int, rows: np.ndarray, columns: np.ndarray, starting: bool
    ) -> Edges:
        parts = self.machine, self.gearbox, self.road, self.grid
        return segment(*parts, index, rows, columns)

    def _held_edges(self, first: int, last: int) -> list[Edges]:
        parts = self.machine, self.gearbox, self.road, self.grid
        return [held_edges(*parts, first, last, pull) for pull in (False, True)]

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
        parts = self.machine, self.gearbox, self.road
        rows, speed, current = [], v0, previous_gear
        for index in range(start, start + span):
            final = index == start + span - 1
            before = current
            current = settle(
                self.machine, self.gearbox, before, speed, float(pull), self._able
            )
            end = v1 if final else free_end(*parts, index, speed, current, pull)
            done = ride(*parts, index, speed, end, current, not (final or pull))
            rows.append(
                PlanRow(
                    index,
                    speed,
                    end,
                    before,
                    current,
                    done.duration,
                    done.fuel,
                    done.load,
                    max(0.0, done.brake),
                    done.drive,
                )
            )
            speed = end
        return rows

    def trace(self, row: PlanRow, duration: float, density: float) -> EngineTrace:
        done = ride(
            self.machine,
            self.gearbox,
            self.road,
            row.index,
            row.v0,
            row.v1,
            row.gear,
            False,
        )
        first, last, locked = done.first_rpm, done.last_rpm, done.locked
        return EngineTrace(
            gear=row.gear,
            clutch=locked,
            shifting=False,
            rpm=(first + last) / 2,
            points=[(0.0, first, locked), (duration, last, locked)],
            shifts=[] if row.gear == row.previous_gear else [(0.0, row.gear)],
            slip_s=0.0 if locked else duration,
            slip_j=done.slip_j,
        )
