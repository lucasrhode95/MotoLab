"""How a vehicle with a clutch moves over one interval."""

from typing import Any

import numpy as np

from ..physics.forces import G
from ..units import RPM_TO_RAD_S, Numeric
from .route_model import RouteModel


class ManualMotion(RouteModel):
    """Riding declutched or in gear, at any throttle, and through a gear change."""

    def _set_gearbox(self) -> None:
        """Clutch limits and the engine speeds a standing start may hold."""
        engine = self.vehicle.engine
        self.clutch_torque_limit = self.vehicle.drivetrain.clutch_capacity_nm
        idle = engine.idle_rpm
        peak_rpm = max(self.curve.points, key=lambda point: point.torque_nm).rpm
        cap = max(idle, min(engine.redline_rpm * 0.92, max(1.2 * idle, peak_rpm)))
        options = {cap, *(min(idle * ratio, cap) for ratio in (1.2, 1.5, 2, 3))}
        self.launch_rpms = tuple(sorted(options))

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

    def _idle_flow(self, density: Numeric) -> Numeric:
        """Fuel flow with the vehicle stopped and the engine running."""
        return self.engine.idle_fuel(density)

    def _strongest_push(self) -> float:
        """More force than the driveline can ever put on the road, in newtons."""
        efficiency = self.vehicle.drivetrain.efficiency
        return self.clutch_torque_limit * self.wheel_torque_ratios[0] * efficiency

    def _held(
        self,
        index: int | np.ndarray,
        v0: Numeric,
        v1: Numeric,
        mode: int | np.ndarray,
        *,
        closed: bool,
        brake_only=False,
        gap: Numeric = 0.0,
        work: Numeric = 0.0,
    ) -> Any:
        """Terms of intervals ridden declutched (mode 0) or in gear ``mode``.

        Arguments broadcast. In gear, ``closed`` holds the throttle closed;
        otherwise the engine supplies the demand. Brakes cover the
        remaining force, so a negative brake marks an infeasible pair.
        In gear, a shift keeps the clutch open for the first ``gap`` seconds and
        takes ``work`` from the wheels as it closes; an upshift gives work back.
        """
        vehicle = self.vehicle
        road = self._road_arrays(index)
        mean = (v0 + v1) / 2
        acceleration = (v1**2 - v0**2) / (2 * road["length"])
        air = mean + road["headwind"]
        force = (
            self.inertial_mass * acceleration
            + road["resist"]
            + road["drag"] * air * abs(air)
        )
        duration = road["length"] / np.maximum(mean, 1e-9)
        share = np.maximum(1 - gap / duration, 1e-9)
        sync_force = work / road["length"]
        needed = (force + sync_force) / share
        mode = np.asarray(mode)
        efficiency = vehicle.drivetrain.efficiency
        ratio = self.mode_ratio[mode]
        rpm = mean * self.mode_factor[mode]
        crank = self.crank_inertia * ratio * acceleration + self._drag(rpm)
        demand = (
            np.full(np.broadcast(force, rpm).shape, -1e9)
            if closed
            else needed / ratio * np.where(needed >= 0, 1 / efficiency, efficiency)
            + crank
        )
        operation = self.engine.operate(
            np.maximum(rpm, 1.0), demand, road["density"], shaft_only=brake_only
        )
        shaft = operation if brake_only else operation[0]
        wheel = shaft - crank
        engaged = mode > 0
        drive = np.where(
            engaged,
            wheel * ratio * np.where(wheel >= 0, efficiency, 1 / efficiency) * share
            - sync_force,
            0,
        )
        brake = drive - force
        if brake_only:
            return brake
        _, load, flow = operation
        flow = flow * road["burn"]
        coupled = np.where(engaged, share, 0.0) * duration
        fuel = flow * coupled + road["idle_flow"] * (duration - coupled)
        load = np.where(engaged, load, 0.0)
        tip_cost = 0.0
        if np.any(gap):
            # The throttle was closed for the shift.
            idle = vehicle.engine.idle_rpm
            opening = np.where(np.asarray(gap) > 0, load, 0.0)
            tip_cost, extra = self.score.tip_in(
                np.maximum(v0 * self.mode_factor[mode], idle), opening, flow, coupled
            )
            fuel = fuel + extra
        band = (road["lower"], road["target"], road["upper"])
        tracking = np.where(
            road["banded"], self.score.tracking_cost(v0, v1, duration, band), 0.0
        )
        cost = self.score.time_cost(duration, tracking) + self.score.fuel_cost(fuel)
        cost += (
            self.score.brake_cost(brake, road["brake_capacity"], duration) + tip_cost
        )
        factor = self.mode_factor[mode]
        cost += self.score.rev_cost(v0 * factor, v1 * factor, duration)
        cost += np.where(engaged, self.score.lug_cost(rpm, load, coupled), 0.0)
        if np.any(road["curvature"]):
            _, fraction = self.corner_load(v0, v1, road["curvature"], road["grip"])
            cost += self.score.corner_cost(fraction, duration)
        return duration, fuel, load, brake, drive, cost

    def _natural(
        self, index: int | np.ndarray, v0: Numeric, mode: int | np.ndarray
    ) -> np.ndarray:
        """End speed of unbraked declutched or closed-throttle intervals.

        Declutched, the mean-speed force balance is a quadratic in the end
        speed. In gear, Newton steps start from that solution. The result is
        nudged down so any residual becomes a small brake force, keeping the
        interval physically valid and its energy balance exact.
        """
        road = self._road_arrays(index)
        inertia = self.inertial_mass / (2 * road["length"])
        drag = road["drag"]
        offset = v0 / 2 + road["headwind"]
        shape = np.broadcast(v0, offset, mode).shape
        result = np.full(shape, np.nan)
        for sign in (1, -1):
            a = inertia + sign * drag / 4
            b = sign * drag * offset
            c = sign * drag * offset**2 + road["resist"] - inertia * v0**2
            disc = b**2 - 4 * a * c
            root = (-b + np.sqrt(np.maximum(disc, 0))) / (2 * a)
            ok = (disc >= 0) & (root >= 0) & (sign * (root / 2 + offset) >= 0)
            result = np.where(np.isnan(result) & ok, root, result)
        engaged = np.broadcast_to(np.asarray(mode) > 0, shape)
        if engaged.any():
            speed = np.nan_to_num(result, nan=0.0)
            step = 1e-4
            for _ in range(4):
                brake = self._held(index, v0, speed, mode, closed=True, brake_only=True)
                ahead = self._held(
                    index, v0, speed + step, mode, closed=True, brake_only=True
                )
                slope = (ahead - brake) / step
                change = np.divide(
                    brake, slope, out=np.zeros_like(brake), where=slope < 0
                )
                speed = np.maximum(0.0, speed - np.where(engaged, change, 0))
            brake = self._held(index, v0, speed, mode, closed=True, brake_only=True)
            converged = abs(brake) <= 1e-6 * self.inertial_mass * G
            result = np.where(engaged, np.where(converged, speed, np.nan), result)
        return np.where(result > 1e-6, result - 1e-7, np.nan)

    def _pull(
        self,
        index: np.ndarray,
        v0: np.ndarray,
        gear: np.ndarray,
        gap: Numeric = 0.0,
        work: Numeric = 0.0,
    ) -> np.ndarray:
        """End speed of intervals ridden at full throttle in one gear.

        Newton steps on the force balance at the mean speed. As in
        ``_natural``, the result is nudged down to keep the interval valid.
        ``gap`` and ``work`` are those of ``_held``.
        """
        road = self._road_arrays(index)
        ratio, factor = self.mode_ratio[gear], self.mode_factor[gear]
        lever = ratio * self.vehicle.drivetrain.efficiency
        length = road["length"]
        crank = self.crank_inertia * ratio
        # Only an open clutch lets the vehicle slow down here.
        slowest = np.where(np.asarray(gap) > 0, v0 / 2, v0)

        def surplus(v1: np.ndarray) -> np.ndarray:
            mean = (v0 + v1) / 2
            acceleration = (v1**2 - v0**2) / (2 * length)
            rpm, air = mean * factor, mean + road["headwind"]
            torque = self.engine.torque(1.0, rpm, road["density"])
            torque = torque * self._governor(rpm) - self._drag(rpm)
            share = np.maximum(0, 1 - gap * mean / length)
            return (
                (torque - crank * acceleration) * lever * share
                - work / length
                - self.inertial_mass * acceleration
                - road["resist"]
                - road["drag"] * air * abs(air)
            )

        inertia = (self.inertial_mass + crank * lever) / (2 * length)
        speed = np.sqrt(v0**2 + np.maximum(0, surplus(v0)) / inertia)
        step = 1e-4
        for _ in range(4):
            force = surplus(speed)
            slope = (surplus(speed + step) - force) / step
            change = np.divide(force, slope, out=np.zeros_like(force), where=slope < 0)
            speed = np.maximum(slowest, speed - change)
        converged = abs(surplus(speed)) <= 1e-6 * self.inertial_mass * G
        return np.where(converged, speed - 1e-7, np.nan)

    def _through_shift(
        self,
        index: np.ndarray,
        speed: np.ndarray,
        gear: np.ndarray,
        gap: np.ndarray,
        work: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Carry gear shifts with ``gap`` seconds left through one interval.

        Returns whether the clutch closes in it, the end speed with full
        throttle from then on, and the end speed without closing the clutch.
        """
        coasted = self._natural(index, speed, 0)
        closes = gap * (speed + coasted) < 2 * self.road["length"][index]
        reached = coasted.copy()
        k = np.flatnonzero(closes)
        reached[k] = self._pull(index[k], speed[k], gear[k], gap[k], work[k])
        return closes, reached, coasted

    def engagement(
        self, gear: int, v0: Numeric, prior: int | None
    ) -> tuple[Numeric, Numeric, Numeric, Numeric]:
        """Clutch delay, work drawn from the wheels and slip heat at engagement.

        ``prior`` is ``None`` from the declutched state or the previous gear for
        a shift. The clutch brings the crank from its free speed to the gearbox
        speed: the wheels supply J·ω·(ω − ω₀), of which ½J·(ω − ω₀)² is slip
        heat and the remainder the crank's kinetic energy.
        """
        engine = self.vehicle.engine
        idle = engine.idle_rpm * RPM_TO_RAD_S
        target = v0 * self.rpm_factors[gear - 1] * RPM_TO_RAD_S
        shifting = prior is not None
        if shifting:
            start = np.maximum(v0 * self.rpm_factors[prior - 1], engine.idle_rpm)
            losses = (
                self.engine.fmep(start) + self.engine.pumping
            ) * self.engine.mep_to_torque
            start = np.maximum(
                idle,
                start * RPM_TO_RAD_S
                - losses * self.vehicle.drivetrain.shift_time_s / self.crank_inertia,
            )
        else:
            start = idle
        # Below idle, the first-gear launch slips at launch RPM instead.
        start = np.where(target > idle, start, target)
        difference = target - start
        sync_time = self.vehicle.drivetrain.clutch_engage_s + np.minimum(
            self.vehicle.drivetrain.clutch_sync_max_s,
            self.crank_inertia * abs(difference) / self.clutch_torque_limit,
        )
        delay = sync_time + (self.vehicle.drivetrain.shift_time_s if shifting else 0)
        work = self.crank_inertia * target * difference
        heat = 0.5 * self.crank_inertia * difference**2
        return delay, work, heat, sync_time

    def spin_up(self, rpm: float, density: float) -> tuple[float, float]:
        idle = self.vehicle.engine.idle_rpm
        midpoint = (idle + rpm) / 2
        torque = float(self.engine.torque(1.0, midpoint, density))
        time = self.crank_inertia * (rpm - idle) * RPM_TO_RAD_S / max(torque, 1e-9)
        return time, time * float(self.engine.operate(midpoint, torque, density)[2])
