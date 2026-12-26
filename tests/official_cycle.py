"""The European NEDC fuel test and a stepped sprint, driven through the vehicle physics.

The NEDC is made of straight lines in speed over time, so it can be rebuilt
exactly from its definition (UN Regulation 83, Annex 4).
"""

from collections.abc import Callable

import numpy as np

from motolab.domain import Vehicle
from motolab.physics import (
    AIR_REFERENCE,
    EngineModel,
    G,
    drive_limits,
    estimate_curve,
    gearbox_drag,
    overall_ratios,
    rpm_per_mps,
)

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
        torque += gearbox_drag(vehicle.drivetrain, rpm)
        torque += vehicle.engine.crank_inertia_kg_m2 * lever * acceleration
        return float(engine.operate(rpm, torque, AIR_REFERENCE)[2])

    return flow


def litres_per_100_km(
    vehicle: Vehicle, flow: Callable[[float, float], float]
) -> tuple[float, float, float]:
    """City, road and combined consumption on the NEDC."""
    totals = []
    for cycle, repeats in ((CITY, 4), (ROAD, 1)):
        trace = speeds(cycle)
        middle, change = (trace[1:] + trace[:-1]) / 2, np.diff(trace)
        idle = flow(0.0, 0.0)
        fuel = sum(
            flow(speed, rate) if speed else idle for speed, rate in zip(middle, change)
        )
        totals.append((repeats * fuel, repeats * middle.sum()))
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
            push = (torque - gearbox_drag(drive, rpm)) * lever
            grip, _ = drive_limits(chassis, mass * G, 0.0, mass, acceleration)
            push = min(push, float(grip))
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
        torque = curve.at(rpm) - gearbox_drag(vehicle.drivetrain, rpm)
        push = torque * ratio / vehicle.chassis.wheel_radius_m
        push = push * vehicle.drivetrain.efficiency
        moving = (push >= resistance(vehicle, mass, speed)) & (
            rpm <= vehicle.engine.redline_rpm
        )
        best = max(best, speed[moving].max(initial=0.0))
    return float(best * 3.6)
