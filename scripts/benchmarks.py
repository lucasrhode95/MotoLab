"""Print the result tables of docs/simulation.md, ready to paste.

Run one table or all of them:

    uv run --locked python scripts/benchmarks.py [coasting|uncertainty|grid|cuts]
"""

import sys
from collections.abc import Callable
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np

from motor_lab.physics.driveline import gearbox_drag, overall_ratios, rpm_per_mps
from motor_lab.physics.engine import AIR_REFERENCE, EngineModel, indicated_efficiency
from motor_lab.physics.forces import G
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.planning import stretches
from motor_lab.planning.solve import solve
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import Store
from motor_lab.vehicles import Vehicle

BIKE = "haojue-chopper-road-150"
CAR = "hyundai-hb20-1-6-mt-2018"
PAYLOAD_KG = 80.0


def row(*cells: Any) -> None:
    print("|", " | ".join(str(cell) for cell in cells), "|", flush=True)


def steady_km_per_litre(vehicle: Vehicle, speed: float) -> float:
    """Economy at a constant speed on a flat road, in the best gear."""
    engine = EngineModel(vehicle.engine, estimate_curve(vehicle.engine), vehicle.fuel)
    chassis, gearbox = vehicle.chassis, vehicle.drivetrain
    mass = chassis.reference_mass_kg + PAYLOAD_KG
    force = chassis.rolling_coefficient * mass * G
    force += 0.5 * AIR_REFERENCE * chassis.drag_area_m2 * speed**2
    best = 0.0
    for ratio, factor in zip(overall_ratios(vehicle), rpm_per_mps(vehicle)):
        rpm = speed * factor
        torque = force * chassis.wheel_radius_m / ratio / gearbox.efficiency
        torque += gearbox_drag(gearbox.drag_nm, gearbox.drag_nm_per_krpm, rpm)
        _, full = engine.limits(rpm, AIR_REFERENCE)
        if vehicle.engine.idle_rpm <= rpm <= vehicle.engine.redline_rpm:
            if torque <= full:
                flow = float(engine.operate(rpm, torque, AIR_REFERENCE)[2])
                best = max(best, speed * vehicle.fuel.density_kg_l / flow / 1000)
    return best


def best_ride(vehicle: Vehicle, speed: float, length: float) -> dict[str, Any]:
    """The cheapest way to cover a flat road at an average speed.

    It starts and ends at that speed, so no plan gains from slowing down.
    """
    # The arrival target is soft, so aim early until the average fits.
    target = length / speed
    for _ in range(4):
        route = Route(schema_version=1, length_m=length, time_goal_s=target)
        settings = Settings(
            objective="economy",
            start_speed_mps=speed,
            finish="start_speed",
            payload_kg=PAYLOAD_KG,
            initial_fuel_l=None,
        )
        trip = solve(route, vehicle, settings)
        late = trip["summary"]["travel_time_s"] / (length / speed)
        if late < 1.003:
            break
        target /= late
    return trip


def coasting(vehicles: dict[str, Vehicle]) -> None:
    """Pulse and glide against steady riding."""
    for name, vehicle in vehicles.items():
        print(f"\n{vehicle.name}")
        row("Average", "Steady", "Best plan", "Gain", "Speeds used")
        row("---", "---:", "---:", "---:", "---")
        for kph in (40, 60, 80) if name == BIKE else (60, 80, 100):
            trip = best_ride(vehicle, kph / 3.6, 3000.0)
            summary = trip["summary"]
            steady = steady_km_per_litre(vehicle, kph / 3.6)
            best = summary["distance_m"] / 1000 / summary["fuel_l"]
            average = summary["distance_m"] / summary["travel_time_s"] * 3.6
            used = [sample["speed_mps"] * 3.6 for sample in trip["telemetry"]]
            row(
                f"{average:.0f} km/h",
                f"{steady:.1f} km/L",
                f"{best:.1f} km/L",
                f"{best / steady - 1:+.0%}",
                f"{min(used):.0f} to {max(used):.0f} km/h",
            )


def uncertainty(vehicles: dict[str, Vehicle]) -> None:
    """How much each guessed value moves the economy at a steady speed."""
    changes = {
        "Rolling resistance +25%": {"chassis": {"rolling_coefficient": 1.25}},
        "Air drag +10%": {"chassis": {"drag_area_m2": 1.10}},
        "Gearbox losses +50%": {"drivetrain": {"loss": 1.5}},
        "Engine efficiency -8%": {"engine": {"indicated_efficiency": 0.92}},
        "Engine friction +25%": {"engine": {"friction": 1.25}},
        "Alternator and lights +50%": {"engine": {"accessory_power_w": 1.5}},
    }

    def changed(vehicle: Vehicle, parts: dict[str, dict[str, float]]) -> Vehicle:
        data = vehicle.model_dump()
        engine, drivetrain = data["engine"], data["drivetrain"]
        for part, factors in parts.items():
            for field, factor in factors.items():
                if field == "loss":
                    share = 1 - drivetrain["efficiency"]
                    drivetrain["efficiency"] = 1 - share * factor
                elif field == "friction":
                    engine["friction"] = {
                        key: value * factor for key, value in engine["friction"].items()
                    }
                elif field == "indicated_efficiency":
                    engine[field] = indicated_efficiency(vehicle.engine) * factor
                else:
                    data[part][field] *= factor
        return type(vehicle).model_validate(data)

    cases = [(vehicles[BIKE], 60), (vehicles[CAR], 90)]
    base = [steady_km_per_litre(vehicle, kph / 3.6) for vehicle, kph in cases]
    row("Change", *(f"{vehicle.name}, {kph} km/h" for vehicle, kph in cases))
    row("---", "---:", "---:")
    row("As bundled", *(f"{value:.1f} km/L" for value in base))
    together = {"chassis": {}, "drivetrain": {}, "engine": {}}
    for label, parts in changes.items():
        for part, factors in parts.items():
            together[part].update(factors)
        values = [
            steady_km_per_litre(changed(vehicle, parts), kph / 3.6)
            for vehicle, kph in cases
        ]
        row(label, *(f"{new / old - 1:.0%}" for new, old in zip(values, base)))
    values = [
        steady_km_per_litre(changed(vehicle, together), kph / 3.6)
        for vehicle, kph in cases
    ]
    row("All together", *(f"{new / old - 1:.0%}" for new, old in zip(values, base)))


def hills(length: float) -> Route:
    points = [
        {
            "distance_m": float(distance),
            "elevation_m": 20 * np.sin(distance / 500),
            "reference_speed_mps": 25.0 if distance // 2000 % 2 else 20.0,
            "max_speed_mps": 28.0,
        }
        for distance in np.arange(0, length + 1, 250)
    ]
    return Route.model_validate(
        {"schema_version": 1, "length_m": length, "points": points}
    )


def grid(vehicles: dict[str, Vehicle]) -> None:
    """How much the answer depends on the speed grid it starts from."""
    row("Vehicle", "Starting speed step", "Score", "Time", "Fuel")
    row("---", "---:", "---:", "---:", "---:")
    for vehicle in vehicles.values():
        for step in (0.5, 1.0, 2.0):
            settings = Settings(speed_step_mps=step, initial_fuel_l=None)
            trip = solve(hills(4000.0), vehicle, settings)
            summary = trip["summary"]
            row(
                vehicle.name,
                f"{step * 3.6:.1f} km/h",
                f"{trip['solver']['objective']:.4f}",
                f"{summary['travel_time_s']:.1f} s",
                f"{summary['fuel_l'] * 1000:.1f} mL",
            )


def cuts(vehicles: dict[str, Vehicle]) -> None:
    """A route planned whole and the same route planned in stretches."""
    settings = Settings(initial_fuel_l=None)
    route = hills(20_000.0)
    row("Vehicle", "Planned", "Score", "Time", "Fuel")
    row("---", "---", "---:", "---:", "---:")
    for vehicle in vehicles.values():
        for label, whole_m in (("whole", 25_000), ("in stretches", 5_000)):
            stretches.WHOLE_M = whole_m
            stretches.SHORTEST_M, stretches.LONGEST_M = 5_000, 8_000
            trip = stretches.solve_trip(route, vehicle, settings)
            summary = trip["summary"]
            row(
                vehicle.name,
                label,
                f"{trip['solver']['objective']:.4f}",
                f"{summary['travel_time_s']:.1f} s",
                f"{summary['fuel_l'] * 1000:.0f} mL",
            )


TABLES: dict[str, Callable[[dict[str, Vehicle]], None]] = {
    "coasting": coasting,
    "uncertainty": uncertainty,
    "grid": grid,
    "cuts": cuts,
}


def main() -> None:
    with TemporaryDirectory() as folder:
        store = Store(Path(folder))
        vehicles = {key: store.vehicle(key) for key in (BIKE, CAR)}
    for name in sys.argv[1:] or TABLES:
        print(f"\n## {name}")
        TABLES[name](vehicles)


if __name__ == "__main__":
    main()
