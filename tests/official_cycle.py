"""The European NEDC fuel test and a stepped sprint, driven through the vehicle physics.

The NEDC is made of straight lines in speed over time, so it can be rebuilt
exactly from its definition (UN Regulation 83, Annex 4).
"""

from collections.abc import Callable

import numpy as np
from routes import make_route

from motor_lab.physics.driveline import gearbox_drag, overall_ratios, rpm_per_mps
from motor_lab.physics.engine import AIR_REFERENCE, EngineModel, cold_engine_excess
from motor_lab.physics.forces import G, axles_of, drive_limits
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning.automatic import AutomaticModel, gearbox_of
from motor_lab.planning.automatic_motion import pedal_for, ride, settle
from motor_lab.planning.motion import road_force
from motor_lab.settings import Settings
from motor_lab.units import RPM_TO_RAD_S
from motor_lab.vehicles import Vehicle

# Seconds and the speed reached at their end, in km/h.
CITY = """11 0, 4 15, 8 15, 5 0, 21 0, 5 15, 2 15, 5 32, 24 32, 11 0, 21 0, 5 15,
2 15, 9 35, 2 35, 8 50, 12 50, 8 35, 13 35, 12 0, 7 0"""
ROAD = """20 0, 5 15, 2 15, 9 35, 2 35, 8 50, 2 50, 13 70, 50 70, 8 50, 69 50, 13 70,
50 70, 35 100, 30 100, 20 120, 10 120, 16 80, 8 50, 10 0, 20 0"""


def speeds(cycle: str) -> np.ndarray:
    """Speed at every second, in m/s."""
    trace = [0.0]
    for step in cycle.split(","):
        seconds, end = step.split()
        trace.extend(np.linspace(trace[-1], float(end), int(seconds) + 1)[1:])
    return np.array(trace) / 3.6


def drag_at(vehicle: Vehicle, rpm: float) -> float:
    box = vehicle.drivetrain
    return gearbox_drag(box.drag_nm, box.drag_nm_per_krpm, rpm)


def test_gear(speed: float, acceleration: float) -> int:
    """The gears the test prescribes, with the sixth used at 100 km/h and above."""
    steady = abs(acceleration) < 0.01
    limits = (15, 35, 50, 69.5, 100) if not steady else (15, 32, 49, 69, 99)
    return 1 + sum(speed * 3.6 > limit + 0.1 for limit in limits)


def resistance(vehicle: Vehicle, mass: float, speed: float) -> float:
    chassis = vehicle.chassis
    drag = 0.5 * AIR_REFERENCE * chassis.drag_area_m2 * speed**2
    return drag + chassis.rolling_coefficient * mass * G


def manual_flow(vehicle: Vehicle, mass: float) -> Callable[[float, float], float]:
    """Fuel flow in kg/s at a speed and acceleration, in the prescribed gear."""
    engine = EngineModel(vehicle.engine, estimate_curve(vehicle.engine), vehicle.fuel)
    ratios, factors = overall_ratios(vehicle), rpm_per_mps(vehicle)
    inertia = mass + vehicle.wheel_mass_kg()

    def flow(speed: float, acceleration: float) -> float:
        gear = min(test_gear(speed, acceleration), len(ratios)) - 1
        rpm = speed * factors[gear]
        if rpm < vehicle.engine.idle_rpm:  # slipping or open clutch
            if acceleration <= 0:
                return float(engine.idle_fuel(AIR_REFERENCE))
            rpm = vehicle.engine.idle_rpm
        lever = ratios[gear] / vehicle.chassis.wheel_radius_m
        force = inertia * acceleration + resistance(vehicle, mass, speed)
        efficiency = vehicle.drivetrain.efficiency
        torque = force / lever * (1 / efficiency if force > 0 else efficiency)
        torque += drag_at(vehicle, rpm)
        torque += vehicle.engine.crank_inertia_kg_m2 * lever * acceleration
        return float(engine.operate(rpm, torque, AIR_REFERENCE)[2])

    return flow


def litres_per_100_km(
    vehicle: Vehicle, flow: Callable[[float, float], float], *, cold=False
) -> tuple[float, float, float]:
    """City, road and combined consumption on the NEDC."""
    idle = flow(0.0, 0.0)

    def burned(trace: np.ndarray) -> list[float]:
        middle, change = (trace[1:] + trace[:-1]) / 2, np.diff(trace)
        return [flow(v, rate) if v else idle for v, rate in zip(middle, change)]

    return _consumption(vehicle, burned, cold)


def _consumption(
    vehicle: Vehicle, burned: Callable[[np.ndarray], list[float]], cold: bool
) -> tuple[float, float, float]:
    """Litres per 100 km from the fuel of each second of a cycle, in kg.

    The city cycle runs four times and then the road cycle once. A cold test
    starts at 23 °C, within the 20 to 30 °C the regulation allows.
    """
    totals, driven = [], 0.0
    for cycle, repeats in ((CITY, 4), (ROAD, 1)):
        trace = speeds(cycle)
        warm = np.array(burned(trace))
        steps = np.cumsum((trace[1:] + trace[:-1]) / 2)
        fuel = 0.0
        for _ in range(repeats):
            extra = [
                cold_engine_excess(vehicle.engine.cold_start, driven + d, 296.15)
                for d in steps
            ]
            fuel += float(warm @ (1 + cold * np.array(extra)))
            driven += steps[-1]
        totals.append((fuel, repeats * steps[-1]))
    totals.append(tuple(np.sum(totals, axis=0)))
    return tuple(
        fuel / vehicle.fuel.density_kg_l / metres * 1e5 for fuel, metres in totals
    )


def manual_sprint(vehicle: Vehicle, mass: float, target_kph: float) -> float:
    """Seconds from rest at full throttle, in steps of 5 ms."""
    curve = estimate_curve(vehicle.engine)
    drive, chassis = vehicle.drivetrain, vehicle.chassis
    ratios, factors = overall_ratios(vehicle), rpm_per_mps(vehicle)
    launch = vehicle.engine.peak_torque.rpm
    axles = axles_of(chassis)
    speed = time = pause = acceleration = 0.0
    gear, step = 0, 0.005
    while speed < target_kph / 3.6:
        if speed * factors[gear] > 0.97 * vehicle.engine.redline_rpm and gear + 1 < len(
            ratios
        ):
            gear, pause = gear + 1, drive.shift_time_s + drive.clutch_engage_s
        lever = ratios[gear] / chassis.wheel_radius_m * drive.efficiency
        rpm = speed * factors[gear]
        locked = rpm >= launch or gear > 0
        torque = curve.at(max(rpm, launch) if gear == 0 else rpm)
        push = 0.0
        if pause <= 0:
            push = (torque - drag_at(vehicle, rpm)) * lever
            grip, _ = drive_limits(axles, mass * G, 0.0, mass, acceleration)
            push = min(push, grip)
        crank = vehicle.engine.crank_inertia_kg_m2 * ratios[gear] * lever
        inertia = mass + vehicle.wheel_mass_kg()
        if locked and pause <= 0:
            inertia += crank / chassis.wheel_radius_m
        acceleration = (push - resistance(vehicle, mass, speed)) / inertia
        speed, time, pause = speed + acceleration * step, time + step, pause - step
        assert time < 90, "The target speed is out of reach."
    return time


def top_speed_kph(vehicle: Vehicle, mass: float) -> float:
    curve = estimate_curve(vehicle.engine)
    speed = np.linspace(10, 80, 7001)
    best = 0.0
    for ratio, factor in zip(overall_ratios(vehicle), rpm_per_mps(vehicle)):
        rpm = speed * factor
        torque = np.array([curve.at(r) - drag_at(vehicle, r) for r in rpm])
        push = torque * ratio / vehicle.chassis.wheel_radius_m
        push = push * vehicle.drivetrain.efficiency
        moving = (push >= resistance(vehicle, mass, speed)) & (
            rpm <= vehicle.engine.redline_rpm
        )
        best = max(best, speed[moving].max(initial=0.0))
    return float(best * 3.6)


def automatic_litres_per_100_km(
    vehicle: Vehicle, mass: float, *, cold=False
) -> tuple[float, float, float]:
    """The same test with the gearbox's own shift map, second by second."""
    model = automatic_model(vehicle, mass)
    box, able = model.gearbox, np.ones(len(model.ratios) + 1, dtype=bool)
    car = model.machine._replace(
        mass=mass, inertial_mass=mass + vehicle.wheel_mass_kg()
    )

    def burned(trace: np.ndarray) -> list[float]:
        gear, fuel = 1, []
        for v0, v1 in zip(trace, trace[1:]):
            if v0 == v1 == 0:
                fuel.append(float(model._idle_flow(AIR_REFERENCE)))
                gear = 1
                continue
            road = model.road._replace(length=np.array([(v0 + v1) / 2]))
            mean, _, _, force = road_force(car, road, 0, v0, v1)
            gear = settle(car, box, gear, v0, pedal_for(car, box, force, mean), able)
            fuel.append(ride(car, box, road, 0, v0, v1, gear, False).fuel)
        return fuel

    return _consumption(vehicle, burned, cold)


def automatic_model(vehicle: Vehicle, mass: float) -> AutomaticModel:
    route = make_route(100)
    model = AutomaticModel(route, vehicle, Settings(), estimate_curve(vehicle.engine))
    model.road.resist[:] = vehicle.chassis.rolling_coefficient * mass * G
    model.road.drag[:] = 0.5 * AIR_REFERENCE * vehicle.chassis.drag_area_m2
    return model


def automatic_sprint(vehicle: Vehicle, mass: float, target_kph: float) -> float:
    """Seconds from rest at full throttle, engine and car stepped separately."""
    curve, box = estimate_curve(vehicle.engine), vehicle.drivetrain
    converter, axles = gearbox_of(vehicle, curve), axles_of(vehicle.chassis)
    ratios, factors = overall_ratios(vehicle), rpm_per_mps(vehicle)
    crank = vehicle.engine.crank_inertia_kg_m2
    engine = vehicle.engine.idle_rpm * RPM_TO_RAD_S
    speed = time = acceleration = 0.0
    gear, step = 0, 0.002
    while speed < target_kph / 3.6:
        if speed * factors[gear] > 0.97 * vehicle.engine.redline_rpm:
            gear += 1
        turbine = speed * factors[gear] * RPM_TO_RAD_S
        lever = ratios[gear] / vehicle.chassis.wheel_radius_m * box.efficiency
        drag = drag_at(vehicle, speed * factors[gear])
        inertia = mass + vehicle.wheel_mass_kg()
        if gear and turbine >= box.lockup_rpm * RPM_TO_RAD_S:
            engine = turbine
            torque = curve.at(engine / RPM_TO_RAD_S)
            inertia += crank * lever * ratios[gear] / vehicle.chassis.wheel_radius_m
        else:
            ratio = min(turbine / engine, converter.speed_ratio[-1])
            capacity = np.interp(ratio, converter.capacity_ratio, converter.capacity)
            load = capacity * engine**2
            torque = load * np.interp(
                ratio, converter.speed_ratio, converter.multiplication
            )
            full = curve.at(engine / RPM_TO_RAD_S)
            engine = max(turbine, engine + (full - load) / crank * step)
        grip, _ = drive_limits(axles, mass * G, 0.0, mass, acceleration)
        push = min((torque - drag) * lever, grip)
        acceleration = (push - resistance(vehicle, mass, speed)) / inertia
        speed, time = speed + acceleration * step, time + step
    return time
