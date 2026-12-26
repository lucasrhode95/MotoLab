"""Gear shifts last their real time, however short the distance intervals are."""

from itertools import pairwise

import numpy as np
import pytest

from motor_lab.physics.forces import drive_limits
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.manual import ManualModel
from motor_lab.planning.refine import best_path
from motor_lab.planning.solve import solve
from motor_lab.planning.trace import path_rows
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle

CAR, BIKE = "hyundai-hb20-1-6-mt-2018", "haojue-chopper-road-150"
SPRINT = Settings(objective="performance", finish="rolling", high_rpm_threshold=1.0)


@pytest.fixture(scope="module")
def store(tmp_path_factory):
    return Store(tmp_path_factory.mktemp("moto"))


def flat(length: float) -> Route:
    return Route.model_validate({"schema_version": 1, "length_m": length})


def sprint_seconds(
    vehicle: Vehicle, launch_rpm: float, shift_rpm: float, dt=0.005
) -> np.ndarray:
    """Time and speed of a full-throttle 400 m, stepped in time instead of distance."""
    model = ManualModel(flat(400), vehicle, SPRINT, estimate_curve(vehicle.engine))
    loads = model.intervals[0].loads
    drag = 0.5 * loads.density * vehicle.chassis.drag_area_m2
    efficiency = vehicle.drivetrain.efficiency
    time, _ = model.spin_up(launch_rpm, loads.density)
    position, speed, gear, open_s, work = 0.0, 0.0, 1, 0.0, 0.0
    trace = [(time, 0.0)]
    while position < 400:
        ratio = model.wheel_torque_ratios[gear - 1]
        rpm = speed * model.rpm_factors[gear - 1]
        resistance = loads.rolling_n + drag * speed**2
        slipping = gear == 1 and rpm < launch_rpm
        force, mass = 0.0, model.inertial_mass
        if open_s > 0:
            open_s -= dt
            if open_s <= 0:
                speed = np.sqrt(speed**2 - 2 * work / mass)
        elif rpm >= shift_rpm and gear < model.gear_count:
            gear += 1
            open_s, work, _, _ = model.engagement(gear, speed, gear - 1)
        else:
            turning = launch_rpm if slipping else rpm
            torque = float(model.engine.torque(1.0, turning, loads.density))
            force = torque * ratio * efficiency
            if not slipping:
                mass += model.crank_inertia * ratio**2 * efficiency
            for _ in range(5):  # grip depends on the acceleration it allows
                grip, _ = drive_limits(
                    vehicle.chassis,
                    loads.normal_n,
                    0,
                    model.mass,
                    (force - resistance) / mass,
                )
                force = min(force, float(grip))
        acceleration = (force - resistance) / mass
        position += speed * dt + acceleration * dt**2 / 2
        speed += acceleration * dt
        time += dt
        trace.append((time, speed))
    return np.array(trace)


@pytest.mark.parametrize(
    ("name", "launch_rpm", "shift_rpm", "target_kph"),
    [(CAR, 4500, 6400, 100), (BIKE, 6000, 9000, 60)],
)
def test_a_sprint_matches_a_simulation_in_time_steps(
    store, name, launch_rpm, shift_rpm, target_kph
):
    vehicle = store.vehicle(name)
    reference = sprint_seconds(vehicle, launch_rpm, shift_rpm)
    result = solve(flat(400), vehicle, SPRINT)
    assert result["summary"]["travel_time_s"] == pytest.approx(
        reference[-1, 0], rel=0.02
    )

    def seconds_to(trace: np.ndarray) -> float:
        return float(np.interp(target_kph / 3.6, trace[:, 1], trace[:, 0]))

    planned = np.array(
        [(point["time_s"], point["speed_mps"]) for point in result["rpm_trace"]]
    )
    rising = np.maximum.accumulate(planned[:, 1])
    assert seconds_to(np.c_[planned[:, 0], rising]) == pytest.approx(
        seconds_to(reference), rel=0.04
    )


def test_a_shift_crosses_short_intervals(store):
    vehicle = store.vehicle(CAR)
    settings = SPRINT.model_copy(update={"interval_budget": 60})
    model = ManualModel(flat(400), vehicle, settings, estimate_curve(vehicle.engine))
    edges = model.build()
    solution = best_path(model, edges)
    rows = path_rows(model, edges, solution.path)
    assert [(row.index, row.v0) for row in rows[1:]] == [
        (row.index + 1, row.v1) for row in rows[:-1]
    ]
    # The rows of an expanded shift add up to the edge the solver chose.
    path = solution.path
    assert sum(row.time_s for row in rows) == pytest.approx(edges.time_s[path].sum())
    assert sum(row.fuel_kg for row in rows) == pytest.approx(edges.fuel_kg[path].sum())
    shifts = [row for row in rows if row.phase and row.phase.crank_rpm]
    assert len(shifts) > sum(row.phase.locks_at_s is not None for row in shifts) > 0
    for row in shifts:
        assert row.drive_n == 0 or row.gear > 0


def test_a_shift_is_not_a_glide(store):
    settings = SPRINT.model_copy(update={"interval_budget": 60})
    result = solve(flat(400), store.vehicle(CAR), settings)
    shifting = [step for step in result["plan"] if step["shifting"]]
    assert shifting and not any(step["clutch"] for step in shifting)
    assert result["summary"]["unlocked_time_s"] == 0
    assert result["summary"]["clutch_engagements"] == 0
    gears = [shift["gear"] for shift in result["shifts"]]
    assert gears == list(range(2, 2 + len(gears)))
    # The free engine falls to its new speed instead of dropping to idle.
    trace = result["rpm_trace"]
    assert all(point["rpm"] > 2000 for point in trace if point["distance_m"] > 20)
    assert all(b["time_s"] >= a["time_s"] for a, b in pairwise(trace))
