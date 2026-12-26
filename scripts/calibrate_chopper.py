"""Private-data calibration for the annotated Chopper Road 150 test ride.

Run with uv run --locked --with matplotlib python scripts/calibrate_chopper.py
followed by the primary ZIP and an output directory. Optional --supplement
arguments accept the two commute ZIPs. The generated analysis has no GPS coordinates.
"""

import argparse
import json
from dataclasses import dataclass, replace
from datetime import UTC, datetime
from pathlib import Path
from zipfile import ZipFile

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.integrate import cumulative_trapezoid, solve_ivp
from scipy.signal import butter, find_peaks, savgol_filter, sosfiltfilt
from scipy.spatial.transform import Rotation

from motor_lab.physics.driveline import overall_ratios
from motor_lab.physics.engine import AIR_REFERENCE, EngineModel, fmep
from motor_lab.physics.forces import G, road_loads
from motor_lab.physics.torque_curve import estimate_curve
from motor_lab.road import LocalRoad
from motor_lab.storage import BUILTIN, DATA, read_vehicle
from motor_lab.units import RPM_TO_RAD_S

# Elapsed recorder time. Margins exclude power changes and turning at the exits.
COASTS = {"A coast": (737, 769), "B coast": (892, 907)}
PULLS = {"A pull": (698, 734), "B pull": (855, 889), "C fifth": (1019, 1039)}
A_SHIFT_HINTS = np.array([697.0, 698.6, 701.0, 704.2])
C_GLIDE = (1046, 1053)
ANNOTATIONS = ((694, 734), (734, 770), (852, 907), (1008, 1050))


@dataclass(frozen=True)
class Assumptions:
    mass: float = 205.0
    temperature: float = 298.15
    headwind: float = 0.0
    radius: float = 0.283
    efficiency: float = 0.91
    crank_inertia: float = 0.006
    wheel_inertia: float = 0.7

    @property
    def effective_mass(self):
        return self.mass + self.wheel_inertia / self.radius**2


def read_csv(archive, filename):
    """Read epoch nanoseconds as integers, with numeric sensor columns."""
    with archive.open(filename) as file:
        names = file.readline().decode("utf-8-sig").strip().split(",")
        return np.loadtxt(
            file,
            delimiter=",",
            dtype=[(k, "i8" if k == "time" else "f8") for k in names],
        )


def recording_stats(stream):
    delta = np.diff(stream["seconds_elapsed"])
    good = delta[delta > 0]
    return {
        "count": len(stream),
        "start_s": float(stream["seconds_elapsed"][0]),
        "end_s": float(stream["seconds_elapsed"][-1]),
        "hz": float(1 / np.median(good)),
        "non_increasing": int(np.sum(delta <= 0)),
        "gaps_over_twice_median": int(np.sum(delta > 2.05 * np.median(good))),
    }


def xyz(stream):
    return np.column_stack([stream[key] for key in "xyz"])


def location(archive):
    samples = read_csv(archive, "Location.csv")
    valid = (
        (samples["seconds_elapsed"] >= 0)
        & (samples["speed"] >= 0)
        & (samples["horizontalAccuracy"] >= 0)
    )
    records = samples[valid]
    _, indices = np.unique(records["seconds_elapsed"], return_index=True)
    return samples, records[indices]


def location_quality(samples, gps):
    return {
        **recording_stats(samples),
        "invalid_speed": int(np.sum(samples["speed"] < 0)),
        "cached_before_start": int(np.sum(samples["seconds_elapsed"] < 0)),
        "coordinate_distance_m": float(coordinate_distance(gps)[-1]),
        "integrated_speed_distance_m": float(
            np.trapezoid(gps["speed"], gps["seconds_elapsed"])
        ),
        **{
            key: np.quantile(gps[key][gps[key] >= 0], [0.5, 0.9]).tolist()
            for key in (
                "horizontalAccuracy",
                "verticalAccuracy",
                "speedAccuracy",
                "bearingAccuracy",
            )
        },
    }


def coordinate_distance(gps):
    latitude = np.radians(gps["latitude"])
    longitude = np.radians(gps["longitude"])
    da, db = np.diff(latitude), np.diff(longitude)
    hav = (
        np.sin(da / 2) ** 2
        + np.cos(latitude[:-1]) * np.cos(latitude[1:]) * np.sin(db / 2) ** 2
    )
    return np.r_[0.0, np.cumsum(2 * 6371000 * np.arcsin(np.sqrt(hav)))]


def prepare(primary):
    with ZipFile(primary) as archive:
        streams = {
            name: read_csv(archive, name + ".csv")
            for name in (
                "Accelerometer",
                "AccelerometerUncalibrated",
                "Gyroscope",
                "Gravity",
                "Orientation",
                "Barometer",
            )
        }
        raw_gps, gps = location(archive)
    stats = {name: recording_stats(stream) for name, stream in streams.items()}
    stats["Location"] = location_quality(raw_gps, gps)
    a = streams["Accelerometer"]
    origin = int(
        np.median(a["time"] - np.rint(a["seconds_elapsed"] * 1e9).astype(np.int64))
    )
    stats["start_utc"] = datetime.fromtimestamp(origin / 1e9, UTC).isoformat()
    stats["clock_delta_ms"] = {
        name: float(
            np.median(
                (stream["time"] - origin) * 1e-6 - stream["seconds_elapsed"] * 1000
            )
        )
        for name, stream in {**streams, "Location": raw_gps}.items()
    }
    o = streams["Orientation"]
    q = Rotation.from_quat(np.column_stack([o[k] for k in ("qx", "qy", "qz", "qw")]))
    rotation_t = o["seconds_elapsed"]
    g = streams["Gravity"]
    observed_g = np.column_stack(
        [np.interp(rotation_t, g["seconds_elapsed"], g[k]) for k in "xyz"]
    )
    stats["gravity_check"] = {
        "gravity_median_mps2": float(np.median(np.linalg.norm(observed_g, axis=1))),
        "acceleration_median_mps2": float(np.median(np.linalg.norm(xyz(a), axis=1))),
        "uncalibrated_acceleration_median_in_export_units": float(
            np.median(np.linalg.norm(xyz(streams["AccelerometerUncalibrated"]), axis=1))
        ),
        "world_horizontal_gravity_mps2": float(
            np.median(np.linalg.norm(q.apply(observed_g)[:, :2], axis=1))
        ),
        "inverse_horizontal_gravity_mps2": float(
            np.median(np.linalg.norm(q.apply(observed_g, inverse=True)[:, :2], axis=1))
        ),
    }
    imu_t = np.arange(max(0.1, a["seconds_elapsed"][0]), a["seconds_elapsed"][-1], 0.01)
    imu = np.column_stack([np.interp(imu_t, a["seconds_elapsed"], a[k]) for k in "xyz"])
    world_acc = q.apply(
        np.column_stack(
            [np.interp(rotation_t, a["seconds_elapsed"], a[k]) for k in "xyz"]
        )
    )
    world = np.column_stack([np.interp(imu_t, rotation_t, col) for col in world_acc.T])
    # The logged heading is geographic; rotation yaw has an arbitrary origin.
    # Fit a horizontal rotation (two coefficients), with no fitted vertical component.
    bearing = np.interp(
        imu_t, gps["seconds_elapsed"], np.unwrap(np.radians(gps["bearing"]))
    )
    heading_acc = np.column_stack(
        (
            world[:, 0] * np.sin(bearing) + world[:, 1] * np.cos(bearing),
            world[:, 0] * np.cos(bearing) - world[:, 1] * np.sin(bearing),
        )
    )
    t = gps["seconds_elapsed"]
    speed = gps["speed"]
    regular = np.arange(t[0], t[-1], 1)
    gps_acc = np.interp(
        t, regular, savgol_filter(np.interp(regular, t, speed), 5, 2, deriv=1)
    )
    dense = (np.r_[np.diff(t), 1] < 1.25) & (np.r_[1, np.diff(t)] < 1.25)
    moving = (speed > 3) & dense & (gps["bearingAccuracy"] < 35)
    train = moving & (t > 510) & (t < 790)
    hold = moving & (t > 790) & (t < 1100)
    trials, fitted = [], {}
    for name, signal in (("device", imu), ("world_course", heading_acc)):
        for cutoff in (0.4, 0.75, 1.5):
            filtered = sosfiltfilt(
                butter(3, cutoff, fs=100, output="sos"), signal, axis=0
            )
            fits = []
            for lag in np.arange(-2, 2.01, 0.05):
                h = np.column_stack(
                    [
                        *[np.interp(t + lag, imu_t, col) for col in filtered.T],
                        np.ones(len(t)),
                    ]
                )
                weights = np.linalg.lstsq(h[train], gps_acc[train], rcond=None)[0]
                error = h @ weights - gps_acc
                fits.append(
                    (float(np.sqrt(np.mean(error[train] ** 2))), lag, weights, h)
                )
            rmse, lag, weights, h = min(fits, key=lambda fit: fit[0])
            metrics = {
                "projection": name,
                "cutoff_hz": cutoff,
                "imu_offset_s": float(lag),
                "train_rmse_mps2": rmse,
                "holdout_rmse_mps2": float(
                    np.sqrt(np.mean((h[hold] @ weights - gps_acc[hold]) ** 2))
                ),
                "holdout_correlation": float(
                    np.corrcoef(h[hold] @ weights, gps_acc[hold])[0, 1]
                ),
                "weights": weights.tolist(),
            }
            trials.append(metrics)
            fitted[name, cutoff] = (lag, weights, filtered)
    lag, weights, filtered = fitted["device", 0.75]
    # Keep the frozen projection for per-section delay checks.
    projected = filtered @ weights[:-1] + weights[-1]
    local_lag = {}
    for label, (start, end) in {
        "A": (694, 770),
        "B": (852, 907),
        "C": (1008, 1056),
    }.items():
        sel = moving & (t >= start) & (t <= end)
        scan = np.linspace(-4, 2, 121)
        errors = [
            np.mean((np.interp(t[sel] + delay, imu_t, projected) - gps_acc[sel]) ** 2)
            for delay in scan
        ]
        local_lag[label] = float(scan[np.argmin(errors)])
    fast = (
        sosfiltfilt(butter(3, 3, fs=100, output="sos"), imu, axis=0) @ weights[:-1]
        + weights[-1]
    )
    gyro = streams["Gyroscope"]
    gyro_t = gyro["seconds_elapsed"]
    rotation = sosfiltfilt(butter(3, 0.75, fs=100, output="sos"), xyz(gyro), axis=0)
    alpha = np.gradient(rotation, gyro_t, axis=0)
    per_meter = np.linalg.norm(alpha, axis=1) + np.sum(rotation**2, axis=1)
    selected = np.logical_or.reduce(
        [(gyro_t >= start) & (gyro_t <= end) for start, end in ANNOTATIONS]
    )
    stats["rotational_acceleration_bound_mps2_per_m_lever_arm"] = np.quantile(
        per_meter[selected], [0.5, 0.9]
    ).tolist()
    return (
        t,
        speed,
        gps,
        streams,
        stats,
        (imu_t, projected, fast, float(lag), gps_acc, trials, local_lag),
    )


@dataclass(frozen=True)
class Trace:
    time: np.ndarray
    speed: np.ndarray
    distance: np.ndarray
    z: np.ndarray
    pressure: np.ndarray

    def sample(self, time):
        return tuple(
            np.interp(time, self.time, value)
            for value in (self.speed, self.distance, self.z, self.pressure)
        )


def make_traces(t, speed, gps, baro):
    distance = cumulative_trapezoid(speed, t, initial=0)
    kept = baro["seconds_elapsed"] >= 0
    pressure = np.interp(t, baro["seconds_elapsed"][kept], baro["pressure"][kept]) * 100
    raw_gps = gps["altitudeAboveMeanSeaLevel"]
    raw_baro = np.interp(
        t, baro["seconds_elapsed"][kept], baro["relativeAltitude"][kept]
    )
    # Filter on a regular clock, then sample the same original GPS epochs.
    grid = np.arange(t[0], t[-1] + 0.5, 1)

    def smooth(samples, length):
        return np.interp(t, grid, savgol_filter(np.interp(grid, t, samples), length, 2))

    raw_baro += np.median((raw_gps - raw_baro)[t > 30])
    baro_z, gps_z = smooth(raw_baro, 7), smooth(raw_gps, 7)
    # GPS supplies a weak slow baseline for pressure drift. Do not duplicate
    # it as independent evidence of the local road grade.
    drift = smooth(raw_gps - raw_baro, 121)
    traces = {
        name: Trace(t, speed, distance, z, pressure)
        for name, z in {
            "barometer": baro_z,
            "gps": gps_z,
            "fused": baro_z + drift,
            "gps_raw": raw_gps,
            "baro_raw": raw_baro,
        }.items()
    }
    traces["coordinate_distance"] = replace(
        traces["fused"], distance=coordinate_distance(gps)
    )
    return traces, {
        "pressure_hpa_range": (np.quantile(pressure, [0, 1]) / 100).tolist(),
        "relative_to_gps_rms_m": float(
            np.sqrt(np.mean((raw_gps[t > 30] - raw_baro[t > 30]) ** 2))
        ),
        "slow_gps_minus_baro_range_m": np.quantile(
            drift[t > 30], [0.05, 0.95]
        ).tolist(),
    }


def integrals(trace, start, end, assumptions):
    t = np.r_[start, trace.time[(trace.time > start) & (trace.time < end)], end]
    v, s, z, p = trace.sample(t)
    ds, dz = np.diff(s), np.diff(z)
    u = v + assumptions.headwind
    density = p / (287.05 * assumptions.temperature)
    aero = np.sum(
        (density[1:] * u[1:] * abs(u[1:]) + density[:-1] * u[:-1] * abs(u[:-1]))
        * ds
        / 4
    )
    normal = np.sum(np.sqrt(np.maximum(0, ds**2 - dz**2)))
    return (
        0.5 * assumptions.effective_mass * (v[-1] ** 2 - v[0] ** 2)
        + assumptions.mass * G * (z[-1] - z[0]),
        normal,
        aero,
        s[-1] - s[0],
        np.sum((v[1:] + v[:-1]) * ds / 2),
    )


def regression(trace, intervals, assumptions, width=4, stride=None, linear=False):
    rows = []
    for start, end in intervals:
        for a in np.arange(start, end - width + 1e-6, stride or width):
            e, normal, drag, s, v_distance = integrals(trace, a, a + width, assumptions)
            rows.append([-e / s, normal / s, drag / s, v_distance / s])
    observed, constant, aero, velocity = np.asarray(rows).T
    x = (
        np.column_stack((constant, velocity, aero))
        if linear
        else np.column_stack((constant, aero))
    )
    coefficients = np.linalg.lstsq(x, observed, rcond=None)[0]
    leave_one_out = []
    if not linear and len(rows) >= 4:
        for index in range(len(rows)):
            keep = np.arange(len(rows)) != index
            leave_one_out.append(
                np.linalg.lstsq(x[keep], observed[keep], rcond=None)[0]
            )
    return {
        "f0_n": float(coefficients[0]),
        "cda_m2": float(coefficients[-1]),
        "linear_n_s_m": float(coefficients[1]) if linear else 0.0,
        "residual_rms_n": float(np.sqrt(np.mean((x @ coefficients - observed) ** 2))),
        "windows": len(rows),
        "speed_correlation": float(np.corrcoef(velocity, aero)[0, 1]),
        "observations": np.column_stack((aero, observed)).tolist(),
        "leave_one_window_out_range": (
            [
                np.min(leave_one_out, axis=0).tolist(),
                np.max(leave_one_out, axis=0).tolist(),
            ]
            if leave_one_out
            else None
        ),
    }


def configured(vehicle, assumptions, road_fit=None):
    chassis = vehicle.chassis.model_copy(
        update={
            "wheel_radius_m": assumptions.radius,
            "wheel_inertia_kg_m2": assumptions.wheel_inertia,
        }
    )
    if road_fit is not None:
        chassis = chassis.model_copy(
            update={
                "rolling_coefficient": road_fit["f0_n"] / (assumptions.mass * G),
                "drag_area_m2": road_fit["cda_m2"],
            }
        )
    drivetrain = vehicle.drivetrain.model_copy(
        update={"efficiency": assumptions.efficiency}
    )
    return vehicle.model_copy(update={"chassis": chassis, "drivetrain": drivetrain})


def forward(trace, interval, assumptions, vehicle, gear_at):
    """Integrate free speed/distance with the Motor Lab force and torque kernels."""
    start, end = interval
    v0, s0, _, _ = trace.sample(start)
    x = trace.distance - s0
    keep = np.r_[True, np.diff(x) > 1e-6]
    road_s, z, xp = x[keep], trace.z[keep], trace.pressure[keep]
    grade = np.clip(np.gradient(z, road_s), -0.2, 0.2)
    ratios = overall_ratios(vehicle)
    engine = EngineModel(vehicle.engine, estimate_curve(vehicle.engine), vehicle.fuel)

    def equations(time, state):
        distance, speed = state
        speed = max(0, speed)
        slope = np.interp(distance, road_s, grade)
        road = LocalRoad(
            0,
            assumptions.temperature,
            assumptions.headwind,
            np.interp(distance, road_s, xp),
            slope,
            None,
        )
        loads = road_loads(road, vehicle, speed, assumptions.mass)
        gear = gear_at(time, speed)
        force, reflected = 0.0, 0.0
        if gear:
            k = ratios[gear - 1] / assumptions.radius
            rpm = speed * k / RPM_TO_RAD_S
            full = float(
                engine.torque(max(rpm, vehicle.engine.idle_rpm), loads.density)
            )
            limiter = vehicle.engine.limiter_range_rpm
            governor = np.clip((vehicle.engine.redline_rpm - rpm) / limiter, 0, 1)
            force = assumptions.efficiency * k * full * governor
            reflected = assumptions.efficiency * assumptions.crank_inertia * k * k
        return speed, (force - loads.aero_n - loads.rolling_n - loads.grade_n) / (
            assumptions.effective_mass + reflected
        )

    grid = np.linspace(start, end, round((end - start) * 5) + 1)
    solution = solve_ivp(
        equations,
        (start, end),
        (0, v0),
        t_eval=grid,
        max_step=0.1,
        rtol=1e-5,
        atol=1e-6,
    )
    if not solution.success:
        raise RuntimeError(solution.message)
    v, s, _, _ = trace.sample(grid)
    sv = solution.y[1]
    _, boundary = np.unique(solution.y[0], return_index=True)
    comparison = s - s[0] <= solution.y[0, boundary][-1]
    difference_by_distance = (
        np.interp((s - s[0])[comparison], solution.y[0, boundary], sv[boundary])
        - v[comparison]
    )
    result = {
        "rmse_kmh": float(np.sqrt(np.mean((sv - v) ** 2)) * 3.6),
        "rmse_by_distance_kmh": float(
            np.sqrt(np.mean(difference_by_distance**2)) * 3.6
        ),
        "end_error_kmh": float((sv[-1] - v[-1]) * 3.6),
        "distance_error_m": float(solution.y[0, -1] - s[-1] + s[0]),
        "observed_distance_m": float(s[-1] - s[0]),
        "observed_start_kmh": float(v[0] * 3.6),
        "observed_end_kmh": float(v[-1] * 3.6),
        "predicted_peak_kmh": float(max(sv) * 3.6),
        "observed_peak_kmh": float(max(v) * 3.6),
        "acceleration_rmse_mps2": float(
            np.sqrt(np.mean(savgol_filter(sv - v, 15, 2, deriv=1, delta=0.2) ** 2))
        ),
    }
    if v[-1] < v0:
        index = np.flatnonzero(sv <= v[-1])
        result["seconds_to_observed_end_speed"] = [
            end - start,
            float(grid[index[0]] - start) if len(index) else None,
        ]
    else:
        result["seconds_to_speed_kmh"] = {
            str(target): [
                float(grid[indices[0]] - start) if len(indices) else None
                for values in (v, sv)
                for indices in [np.flatnonzero(values >= target / 3.6)]
            ]
            for target in (60, 80, 90)
            if v0 < target / 3.6
        }
    return result, (grid, sv, solution.y[0])


def shift_models(imu, trace, vehicle):
    t, _, fast, lag, *_ = imu
    peaks, props = find_peaks(-fast, prominence=0.35, distance=75)
    times = t[peaks]
    chosen = []
    for hint in A_SHIFT_HINTS:
        close = np.flatnonzero(abs(times - hint) < 0.45)
        selected = close[np.argmax(props["prominences"][close])] if len(close) else None
        if selected is not None:
            chosen.append(times[selected])
    if len(chosen) != 4:
        raise ValueError(
            "The expected four shift candidates could not be resolved for experiment A."
        )
    a = np.array(chosen) - lag
    b = times[(times >= 853) & (times < 889) & (props["prominences"] > 0.65)] - lag
    speeds = trace.sample(a)[0]
    return (
        a,
        b,
        {
            "A_candidates": [
                {
                    "imu_s": float(shift + lag),
                    "aligned_s": float(shift),
                    "speed_kmh": float(v * 3.6),
                    "before_rpm": float(
                        v * ratio / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S)
                    ),
                    "gear_before": i + 1,
                    "gear_after": i + 2,
                    "confidence": "inferred",
                }
                for i, (shift, v, ratio) in enumerate(
                    zip(a, speeds, overall_ratios(vehicle)[:4], strict=True)
                )
            ],
            "B_candidates_aligned_s": b.tolist(),
            "B_gear_intervals": "unresolved",
        },
    )


def gear_schedule(shifts, start_gear=1):
    def at(time, _speed):
        if any(event - 0.15 <= time <= event + 0.20 for event in shifts):
            return 0
        return int(start_gear + np.searchsorted(shifts, time))

    return at


def wheel_output(trace, start, end, assumptions, fit, engine, k=None):
    energy, normal, aero, distance, _ = integrals(trace, start, end, assumptions)
    dt = end - start
    endpoints, _, _, pressure = trace.sample(np.array([start, end]))
    average_speed = distance / dt
    power = (energy + normal * fit["f0_n"] + aero * fit["cda_m2"]) / dt
    result = {
        "start_s": float(start),
        "end_s": float(end),
        "distance_m": float(distance),
        "average_speed_kmh": float(average_speed * 3.6),
        "wheel_power_kw": float(power / 1000),
        "wheel_torque_nm": float(power * assumptions.radius / average_speed),
    }
    if k:
        omega = k * average_speed
        rpm = omega / RPM_TO_RAD_S
        density = np.mean(pressure) / (287.05 * assumptions.temperature)
        loss = fmep(engine.figures, rpm) * engine.figures.mep_to_torque
        observed = (
            power / (omega * assumptions.efficiency)
            + assumptions.crank_inertia * k * np.diff(endpoints)[0] / dt
        )
        reference = (observed + loss) * AIR_REFERENCE / density - loss
        result.update(
            rpm=float(rpm),
            crank_torque_nm=float(observed),
            ref_crank_torque_nm=float(reference),
            ref_crank_power_kw=float(reference * omega / 1000),
            baseline_ref_torque_nm=float(engine.torque(rpm, AIR_REFERENCE)),
            carrier_inertia_correction_nm=float(
                assumptions.crank_inertia * k * np.diff(endpoints)[0] / dt
            ),
        )
    return result


def observe_output(trace, assumptions, fit, engine, ratios, shifts):
    observations = []
    for gear, (start, end) in enumerate(
        zip(np.r_[695, shifts], np.r_[shifts, 734], strict=True), 1
    ):
        low, high = start + 0.5, end - 0.5
        if gear == 1 or high - low < 1.25:
            continue
        windows = (
            [(a, a + 4) for a in np.arange(low, high - 4 + 1e-6, 4)]
            if high - low >= 4
            else [(low, high)]
        )
        for a, b in windows:
            observations.append(
                {
                    **wheel_output(
                        trace,
                        a,
                        b,
                        assumptions,
                        fit,
                        engine,
                        ratios[gear - 1] / assumptions.radius,
                    ),
                    "experiment": "A",
                    "gear": gear,
                    "confidence": "inferred from shift timing",
                }
            )
    for a in np.arange(PULLS["C fifth"][0], PULLS["C fifth"][1], 4):
        observations.append(
            {
                **wheel_output(
                    trace,
                    a,
                    a + 4,
                    assumptions,
                    fit,
                    engine,
                    ratios[4] / assumptions.radius,
                ),
                "experiment": "C",
                "gear": 5,
                "confidence": "rider confirmed",
            }
        )
    return observations


def assess(traces, vehicle, assumptions, imu):
    primary = traces["fused"]
    engine = EngineModel(vehicle.engine, estimate_curve(vehicle.engine), vehicle.fuel)
    ratios = overall_ratios(vehicle)
    combined = list(COASTS.values())
    aero_fits = {
        name: {
            label: regression(trace, intervals, assumptions)
            for label, intervals in {
                "Combined": combined,
                **{label: [val] for label, val in COASTS.items()},
            }.items()
        }
        for name, trace in traces.items()
    }
    fit = aero_fits["fused"]["Combined"]
    fit_options = {
        "Three coefficients": regression(primary, combined, assumptions, linear=True),
        **{
            f"{n}s non-overlap": regression(primary, combined, assumptions, width=n)
            for n in (3, 5, 6)
        },
        "4s overlapping": regression(primary, combined, assumptions, stride=2),
        "Earlier boundaries": regression(
            primary, [(a - 1, b - 1) for a, b in combined], assumptions
        ),
        "Later boundaries": regression(
            primary, [(a + 1, b + 1) for a, b in combined], assumptions
        ),
        **{
            f"{source}, no wheel inertia": regression(
                traces[source], combined, replace(assumptions, wheel_inertia=0)
            )
            for source in ("barometer", "gps")
        },
    }
    a, b, shift_report = shift_models(imu, primary, vehicle)
    output = {
        name: wheel_output(
            primary,
            *times,
            assumptions,
            fit,
            engine,
            ratios[4] / assumptions.radius if name == "C fifth" else None,
        )
        for name, times in PULLS.items()
    }
    output["C fifth"]["grade_pct"] = float(
        (primary.sample(1039)[2] - primary.sample(1019)[2])
        / output["C fifth"]["distance_m"]
        * 100
    )
    output_windows = {
        name: [
            wheel_output(primary, t, t + 4, assumptions, fit, engine)
            for t in np.arange(start, end - 4 + 1e-6, 1)
        ]
        for name, (start, end) in PULLS.items()
    }
    observations = observe_output(primary, assumptions, fit, engine, ratios, a)
    comparison, series = {}, {}
    schedules = {
        **{
            name: (interval, lambda _time, _speed: 0)
            for name, interval in COASTS.items()
        },
        "C possible glide": (C_GLIDE, lambda _time, _speed: 0),
        "A engaged": ((float(a[1] + 0.75), 734), gear_schedule(a)),
        # These are alternative local hypotheses, not observed shift timings.
        "B early shifts (conditional)": (
            (862, 889),
            gear_schedule(np.array([862.1]), 4),
        ),
        "B late shifts (conditional)": (
            (862, 889),
            gear_schedule(np.array([872.7, 883.8]), 3),
        ),
        "C fifth": (PULLS["C fifth"], lambda _time, _speed: 5),
    }
    baseline = configured(vehicle, assumptions)
    proposed = configured(vehicle, assumptions, fit)
    for label, (window, gears) in schedules.items():
        comparison[label], series[label] = {}, {}
        for model, car in (("baseline", baseline), ("candidate", proposed)):
            comparison[label][model], series[label][model] = forward(
                primary, window, assumptions, car, gears
            )
        if label in COASTS:
            other = next(name for name in COASTS if name != label)
            for source in ("fused", "barometer", "gps"):
                car = configured(vehicle, assumptions, aero_fits[source][other])
                cross_label = "held out (" + source + ")"
                comparison[label][cross_label], series[label][cross_label] = forward(
                    traces[source], window, assumptions, car, gears
                )
    variants = {
        "nominal": assumptions,
        "preliminary radius/efficiency, no wheel inertia": replace(
            assumptions, radius=0.2921, efficiency=0.9, wheel_inertia=0
        ),
    }
    for field, values in {
        "mass": (195, 215),
        "temperature": (288.15, 303.15),
        "headwind": (-3, 3),
        "radius": (0.275, 0.2921),
        "efficiency": (0.86, 0.95),
        "crank_inertia": (0.003, 0.010),
        "wheel_inertia": (0.4, 1.0),
    }.items():
        for value in values:
            variants[f"{field} {value:g}"] = replace(assumptions, **{field: value})
    sensitivities = {}
    for name, case in variants.items():
        case_fit = regression(primary, combined, case)
        c = wheel_output(
            primary, *PULLS["C fifth"], case, case_fit, engine, ratios[4] / case.radius
        )
        sensitivities[name] = {
            **{key: case_fit[key] for key in ("f0_n", "cda_m2")},
            **c,
        }
    for source in ("barometer", "gps", "gps_raw", "baro_raw", "coordinate_distance"):
        case_fit = aero_fits[source]["Combined"]
        c = wheel_output(
            traces[source],
            *PULLS["C fifth"],
            assumptions,
            case_fit,
            engine,
            ratios[4] / assumptions.radius,
        )
        sensitivities[source] = {**{k: case_fit[k] for k in ("f0_n", "cda_m2")}, **c}
    # An IMU timing perturbation is assessed separately from the GPS-only energy fit.
    imu_t, projected, _, nominal_lag, *_ = imu
    imu_means = {}
    for lag in (nominal_lag - 0.5, nominal_lag, nominal_lag + 0.5):
        imu_means[f"{lag:.2f}s"] = {
            name: float(
                np.mean(np.interp(np.arange(start, end, 0.05) + lag, imu_t, projected))
            )
            for name, (start, end) in PULLS.items()
        }
    report = {
        "coast_fit": aero_fits,
        "road_fit_alternatives": fit_options,
        "gear_timing": shift_report,
        "output": output,
        "highest_4s_wheel_kw": max(
            x["wheel_power_kw"] for rows in output_windows.values() for x in rows
        ),
        "wheel_windows": output_windows,
        "torque_samples": observations,
        "forward_comparison": comparison,
        "sensitivity": sensitivities,
        "imu_mean_acceleration_timing_sensitivity": imu_means,
        "baseline": {
            "drag_area_m2": vehicle.chassis.drag_area_m2,
            "rolling_coefficient": vehicle.chassis.rolling_coefficient,
        },
        "candidate": {
            "drag_area_m2": proposed.chassis.drag_area_m2,
            "rolling_coefficient": proposed.chassis.rolling_coefficient,
        },
    }
    return report, series


def plot_study(folder, traces, imu, report, series, vehicle):
    trace = traces["fused"]
    t, im, fast, lag, gps_acc, *_ = imu
    speeds = trace.speed * 3.6
    plt.style.use("seaborn-v0_8-whitegrid")

    fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True, layout="constrained")
    ax[0].plot(trace.time / 60, speeds, label="GPS")
    ax[1].plot((t - lag) / 60, im, label="IMU signed projection", lw=0.8)
    ax[1].plot(trace.time / 60, gps_acc, label="GPS derivative", alpha=0.55, lw=0.8)
    for axis in ax:
        for start, end in ANNOTATIONS:
            axis.axvspan(start / 60, end / 60, alpha=0.18, color="tab:orange")
        axis.legend(loc="upper left")
    ax[0].set(
        ylabel="Speed (km/h)", title="Cargo-box recording and experimental sections"
    )
    ax[1].set(xlabel="Elapsed time (minutes)", ylabel="Acceleration (m/s²)")
    fig.savefig(folder / "01-ride-overview.png", dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(4, 3, figsize=(15, 10), sharex="col", layout="constrained")
    a = np.array([row["aligned_s"] for row in report["gear_timing"]["A_candidates"]])
    b = report["gear_timing"]["B_candidates_aligned_s"]
    for col, (name, (start, end)) in enumerate(
        {"A": (693, 772), "B": (851, 910), "C": (1007, 1055)}.items()
    ):
        gps = (trace.time >= start) & (trace.time <= end)
        motion = ((t - lag) >= start) & ((t - lag) <= end)
        axes[0, col].plot(trace.time[gps], speeds[gps], ".-", label="GPS speed")
        axes[1, col].plot(
            (t - lag)[motion], fast[motion], alpha=0.4, lw=0.75, label="3 Hz"
        )
        axes[1, col].plot((t - lag)[motion], im[motion], lw=0.9, label="0.75 Hz")
        for shift in a if name == "A" else b if name == "B" else []:
            for axis in axes[:2, col]:
                axis.axvline(shift, ls="--", lw=1, alpha=0.45, color="tab:red")
        for source in ("gps_raw", "barometer", "fused"):
            axes[2, col].plot(trace.time[gps], traces[source].z[gps], label=source)
        dt = np.gradient(trace.distance[gps])
        slope = np.divide(
            np.gradient(trace.z[gps]), dt, out=np.full_like(dt, np.nan), where=dt > 3
        )
        axes[3, col].plot(trace.time[gps], 100 * slope, label="Fused grade")
        for axis in axes[:, col]:
            axis.set_xlim(start, end)
        axes[0, col].set_title(f"Experiment {name}")
        axes[-1, col].set_xlabel("Elapsed seconds")
    for axis, label in zip(
        axes[:, 0], ["km/h", "m/s²", "Elevation (m)", "Grade (%)"], strict=True
    ):
        axis.set_ylabel(label)
        axis.legend(fontsize=8)
    fig.savefig(folder / "02-experiments-elevation-and-shifts.png", dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(12, 7.5), layout="constrained")
    ax = axes.flat
    for source, fits in report["coast_fit"].items():
        if source.endswith("raw") or source == "coordinate_distance":
            continue
        fitted = fits["Combined"]
        xx, yy = np.array(fitted["observations"]).T
        ax[0].scatter(xx, yy, label=source, s=17, alpha=0.5)
        grid = np.linspace(min(xx), max(xx), 50)
        ax[0].plot(grid, fitted["f0_n"] + fitted["cda_m2"] * grid)
    ax[0].set(
        xlabel="Dynamic pressure (Pa)",
        ylabel="Inferred mean road load (N)",
        title="Coastdown energy windows",
    )
    ax[0].legend()
    for dest, name in zip(ax[1:3], COASTS, strict=True):
        for model, (times, v, _) in series[name].items():
            if model not in ("baseline", "candidate", "held out (fused)"):
                continue
            dest.plot(times - times[0], v * 3.6, label=model)
        times = series[name]["baseline"][0]
        dest.plot(
            times - times[0], trace.sample(times)[0] * 3.6, "k--", label="recorded"
        )
        dest.set(title=name, xlabel="Coast elapsed seconds", ylabel="km/h")
        dest.legend(fontsize=8)
    grid = np.linspace(0, 105, 200)
    dyn = 0.5 * 1.07 * (grid / 3.6) ** 2
    for key, fmt in (("baseline", "--"), ("candidate", "-")):
        data = report[key]
        ax[3].plot(
            grid,
            data["rolling_coefficient"] * 205 * G + grid * 0,
            fmt,
            label=key + " constant",
        )
        ax[3].plot(grid, dyn * data["drag_area_m2"], fmt, label=key + " aero")
    ax[3].set(title="Nominal force components", xlabel="km/h", ylabel="Resistance (N)")
    ax[3].legend(fontsize=8)
    fig.savefig(folder / "03-road-load-and-coastdown.png", dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(13, 11), layout="constrained")
    ax = axes.flat
    for name, window in report["wheel_windows"].items():
        power = [w["wheel_power_kw"] for w in window]
        ax[0].plot([(w["start_s"] + w["end_s"]) / 2 for w in window], power, label=name)
        ax[1].plot([w["average_speed_kmh"] for w in window], power, ".", label=name)
    ax[0].set(title="Reconstructed wheel power", xlabel="Elapsed seconds", ylabel="kW")
    ax[1].set(title="Wheel power by road speed", xlabel="km/h", ylabel="kW")
    engine = EngineModel(vehicle.engine, estimate_curve(vehicle.engine), vehicle.fuel)
    rpm = np.linspace(vehicle.engine.idle_rpm, vehicle.engine.redline_rpm, 400)
    available = engine.torque(rpm, AIR_REFERENCE)
    for dest, field, curve, ylabel in (
        (ax[2], "ref_crank_torque_nm", available, "Torque (N·m)"),
        (
            ax[3],
            "ref_crank_power_kw",
            available * rpm * RPM_TO_RAD_S / 1000,
            "Power (kW)",
        ),
    ):
        dest.plot(rpm, curve, "k--", label="Reference curve, retained")
        for tag in sorted(
            {(w["experiment"], w["gear"]) for w in report["torque_samples"]}
        ):
            pts = [
                w
                for w in report["torque_samples"]
                if (w["experiment"], w["gear"]) == tag
            ]
            dest.scatter(
                [w["rpm"] for w in pts],
                [w[field] for w in pts],
                s=23,
                label=f"{tag[0]} gear {tag[1]}",
            )
        dest.set(xlabel="RPM", ylabel=ylabel)
    for phase, ratio in enumerate(overall_ratios(vehicle)[:5], 1):
        window = np.r_[a[0] - 2, a, a[-1] + 29]
        visible = (trace.time >= window[phase - 1] + 0.25) & (
            trace.time < window[phase] - 0.25
        )
        if phase == 1:
            continue
        ax[4].plot(
            trace.time[visible],
            trace.speed[visible]
            * ratio
            / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S),
            label=f"Gear {phase}",
        )
    ax[4].set(
        xlabel="Elapsed seconds",
        ylabel="RPM",
        title="A inferred gear, excluding shifts and launch",
    )
    c = (trace.time >= 1019) & (trace.time <= 1039)
    ax[5].plot(
        trace.time[c],
        trace.speed[c]
        * overall_ratios(vehicle)[4]
        / (vehicle.chassis.wheel_radius_m * RPM_TO_RAD_S),
        label="Confirmed fifth",
    )
    ax[5].set(xlabel="Elapsed seconds", ylabel="RPM", title="C calculated RPM")
    for dest in ax:
        dest.legend(fontsize=8)
    fig.savefig(folder / "04-wheel-power-and-engine-curves.png", dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(2, 4, figsize=(16, 7), layout="constrained")
    for col, name in enumerate(
        ("A engaged", "B early shifts (conditional)", "C fifth", "C possible glide")
    ):
        for model, (times, v, distance) in series[name].items():
            axes[0, col].plot(times - times[0], v * 3.6, label=model)
            axes[1, col].plot(distance, v * 3.6, label=model)
        times = series[name]["baseline"][0]
        observed, distance, _, _ = trace.sample(times)
        axes[0, col].plot(times - times[0], observed * 3.6, "k--", label="recorded")
        axes[1, col].plot(
            distance - distance[0], observed * 3.6, "k--", label="recorded"
        )
        axes[0, col].set(title=name, xlabel="Elapsed seconds", ylabel="km/h")
        axes[1, col].set(xlabel="Distance from phase start (m)", ylabel="km/h")
    axes[0, 0].legend(fontsize=8)
    fig.savefig(folder / "05-forward-validation.png", dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(13, 7), sharey=True, layout="constrained")
    sensitivity = report["sensitivity"]
    labels = list(sensitivity)
    for axis, quantity, label in zip(
        axes,
        ("f0_n", "cda_m2", "ref_crank_torque_nm"),
        ("Effective constant (N)", "Drag area (m²)", "C reference torque (N·m)"),
        strict=True,
    ):
        axis.scatter([sensitivity[key][quantity] for key in labels], labels, s=18)
        axis.axvline(sensitivity["nominal"][quantity], ls="--", lw=1)
        axis.set_xlabel(label)
    fig.savefig(folder / "06-assumption-sensitivity.png", dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--supplement", type=Path, action="append", default=[])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    vehicle = read_vehicle(DATA.joinpath(f"{BUILTIN}.yaml").read_text(encoding="utf-8"))
    assumptions = Assumptions(
        radius=vehicle.chassis.wheel_radius_m,
        efficiency=vehicle.drivetrain.efficiency,
        crank_inertia=vehicle.engine.crank_inertia_kg_m2,
        wheel_inertia=vehicle.chassis.wheel_inertia_kg_m2,
    )
    t, speed, gps, raw, quality, imu = prepare(args.recording)
    traces, elevation = make_traces(t, speed, gps, raw["Barometer"])
    report, series = assess(traces, vehicle, assumptions, imu)
    supplements = []
    for file in args.supplement:
        with ZipFile(file) as archive:
            samples, observed = location(archive)
            supplements.append(
                {
                    **location_quality(samples, observed),
                    "Accelerometer": recording_stats(
                        read_csv(archive, "Accelerometer.csv")
                    ),
                }
            )
    report.update(
        sensor_quality=quality,
        imu_comparison=imu[-2],
        local_imu_offsets_s=imu[-1],
        elevation=elevation,
        supplemental_quality=supplements,
    )
    (args.output / "summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    candidate = vehicle.model_dump(mode="json", exclude_none=True)
    candidate["name"] = "Haojue Chopper Road 150 — experimental road load"
    candidate["chassis"].update(report["candidate"])
    candidate["sources"] += (
        "\n\nExperimental coastdown fit at 205 kg, 25 °C and zero wind. "
        "The effective rolling coefficient includes unidentified unloaded losses. "
        "Retain the bundled profile for production comparisons."
    )
    read_vehicle(yaml.safe_dump(candidate))
    (args.output / "chopper-road-150-experimental.yaml").write_text(
        yaml.safe_dump(candidate, sort_keys=False, allow_unicode=True), encoding="utf-8"
    )
    plot_study(args.output, traces, imu, report, series, vehicle)


if __name__ == "__main__":
    main()
