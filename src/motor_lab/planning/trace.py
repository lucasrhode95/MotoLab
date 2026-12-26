"""Every interval of a plan, with its speeds, engine, fuel and energy."""

from dataclasses import asdict, dataclass
from math import sqrt
from typing import Any

import numpy as np

from ..physics.forces import road_loads
from ..physics.torque_curve import clamp
from ..road import Band
from .edges import Edges, PlanRow, Wait
from .motion import corner_load
from .route_model import RouteModel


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


def path_rows(model: RouteModel, edges: Edges, path: np.ndarray) -> list[PlanRow]:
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
        if signed_span == 1:
            rows.append(
                _edge_row(edges, edge, start, v0, v1, previous_gear, engaged_gear)
            )
        else:
            rows.extend(
                model.expand(
                    start,
                    signed_span,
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


def plan_result(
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
    if [row.index for row in rows] != list(range(len(model.intervals))):
        raise RuntimeError("The solver did not cover every route interval once.")
    for row in rows:
        index, v0, v1 = row.index, row.v0, row.v1
        brake, drive = row.brake_n, row.drive_n
        wait = waits.get(index)
        wait_s, wait_fuel = (wait.seconds, wait.fuel_kg) if wait else (0.0, 0.0)
        engine_off_wait = wait is not None and wait.engine_off
        duration = row.time_s - wait_s
        left, right = model.stations[index : index + 2]
        road = model.interval_road(left, right)
        length, mid_speed = right - left, (v0 + v1) / 2
        loads = road_loads(road, vehicle, mid_speed, model.mass)
        brake_fraction = brake / min(
            model.road.grip[index],
            model.mass * vehicle.chassis.brake_limit_mps2,
        )
        trace = model.trace(row, duration, loads.density)
        motion_time = duration - trace.hold_s
        acceleration = (v1 - v0) / motion_time
        slip_s += trace.slip_s
        slip_j += trace.slip_j

        def position(offset: float) -> float:
            if offset == duration:
                return right
            moving = max(0, offset - trace.hold_s)
            return left + v0 * moving + 0.5 * acceleration * moving**2

        for shift_time, next_gear in trace.shifts:
            # An automatic is back in first gear before it waits.
            waited = wait_s if shift_time else 0.0
            shifts.append(
                {
                    "distance_m": position(min(duration, shift_time)),
                    "time_s": time + waited + shift_time,
                    "gear": next_gear,
                }
            )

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
        for offset, point_rpm, locked in trace.points:
            rpm_trace.append(
                {
                    "distance_m": position(offset),
                    "time_s": time + wait_s + offset,
                    "rpm": point_rpm,
                    "clutch": locked,
                    "speed_mps": v0 + acceleration * max(0, offset - trace.hold_s),
                }
            )
        if acceleration_to_50 is None and v0 < 50 / 3.6 <= v1:
            acceleration_to_50 = (
                time + wait_s + trace.hold_s + (50 / 3.6 - v0) / acceleration
            )
        peak_speed = max(peak_speed, v1)
        if tracking and road.band:
            tracking.add(road.band, v0, v1, motion_time)
            if trace.hold_s:
                tracking.add(road.band, v0, v0, trace.hold_s)
        aero, rolling, grade = (
            force * length for force in (loads.aero_n, loads.rolling_n, loads.grade_n)
        )
        energy["aero_j"] += aero
        energy["rolling_j"] += rolling
        energy["grade_j"] += grade
        energy["brake_j"] += brake * length
        energy["drive_j"] += drive * length
        controls = {
            "gear": trace.gear,
            "clutch": trace.clutch,
            "shifting": trace.shifting,
            "rpm": trace.rpm,
            "load": row.load,
            "brake": brake_fraction,
            "fuel_kg_s": max(0.0, row.fuel_kg - wait_fuel) / max(duration, 1e-9),
        }
        grip = model.road.grip[index]
        lateral, lateral_fraction = corner_load(
            model.mass, v0, v1, road.curvature_per_m, grip
        )
        controls.update(
            wet_road=model.wet_road[index],
            effective_grip_coefficient=vehicle.chassis.grip_coefficient
            * model.road.grip_scale[index],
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
                    "gear": trace.gear,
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
                "rpm": trace.points[0][1],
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
                "clutch_slip_s": trace.slip_s,
                "clutch_slip_j": trace.slip_j,
                "launch_rpm": trace.launch_rpm,
                **controls,
            }
        )
        time += row.time_s
        fuel += row.fuel_kg
    finish_speed = rows[-1].v1
    telemetry[0]["gear"] = abs(model.initial_gear)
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
            "unlocked_time_s": sum(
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
