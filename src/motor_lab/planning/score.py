"""What a plan is scored on: time, fuel, and riding nobody would enjoy."""

import numpy as np

from ..physics.torque_curve import TorqueCurve, rated_rpm
from ..settings import Settings
from ..units import Numeric
from ..vehicles import Vehicle

SHIFT_COST_S = 0.25
BRAKE_THRESHOLDS = {"economy": 0.25, "balanced": 0.30, "performance": 0.50}
BRAKE_PENALTY_WEIGHT = 20.0
CORNER_THRESHOLDS = {"economy": 0.25, "balanced": 0.30, "performance": 0.45}
CORNER_PENALTY_WEIGHT = 20.0
REV_PENALTY_WEIGHT = 20.0
LUG_PENALTY_WEIGHT = 20.0
# Hesitation seconds are charged like travel seconds in every objective.
TIP_IN_WEIGHT = 1.0


def _positive_moments(a: Numeric, b: Numeric) -> tuple[Numeric, Numeric]:
    """Mean and mean square of the positive part of a linear interval."""
    low, high = np.minimum(a, b), np.maximum(a, b)
    first, last = np.maximum(low, 0), np.maximum(high, 0)
    portion = np.divide(
        last, high - low, out=np.ones_like(last), where=(low < 0) & (high > 0)
    )
    return portion * (first + last) / 2, portion * (
        first**2 + first * last + last**2
    ) / 3


class Score:
    """Turns seconds, fuel and rough riding into one number to minimise."""

    def __init__(
        self, length_m: float, vehicle: Vehicle, settings: Settings, curve: TorqueCurve
    ):
        self.settings = settings
        self.engine = vehicle.engine
        self.time_scale = length_m / 14
        self.fuel_scale = length_m * 0.000025 * vehicle.fuel.density_kg_l
        weights = {
            "economy": (1, 0),
            "performance": (0, 1),
            "balanced": (settings.fuel_weight, 1 - settings.fuel_weight),
        }
        self.fuel_weight, self.time_weight = weights[settings.objective]
        self.brake_threshold = BRAKE_THRESHOLDS[settings.objective]
        self.corner_threshold = CORNER_THRESHOLDS[settings.objective]
        if settings.brake_threshold is not None:
            self.brake_threshold = settings.brake_threshold
        if settings.corner_threshold is not None:
            self.corner_threshold = settings.corner_threshold
        idle = self.engine.idle_rpm
        fraction = settings.lug_ceiling_fraction
        if fraction is None:
            fraction = self.engine.fuel_system.lug_ceiling_fraction
        rated = rated_rpm(self.engine, curve)
        self.lug_ceiling = idle + fraction * max(0.0, rated - idle)
        self.shift_cost = SHIFT_COST_S / self.time_scale
        # One clutch cycle after a declutched glide: effort and wear.
        clutch_fuel = settings.clutch_penalty_ml / 1000 * vehicle.fuel.density_kg_l
        self.clutch_cost = clutch_fuel / self.fuel_scale

    def time_cost(self, seconds: Numeric, tracking: Numeric = 0.0) -> Numeric:
        """Cost of travel time, with that of missing the speed targets."""
        return (tracking + self.time_weight * seconds) / self.time_scale

    def fuel_cost(self, fuel_kg: Numeric) -> Numeric:
        return self.fuel_weight * fuel_kg / self.fuel_scale

    def brake_cost(
        self, force: Numeric, capacity: Numeric, duration: Numeric
    ) -> Numeric:
        excess = np.maximum(0.0, force / capacity - self.brake_threshold)
        return BRAKE_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def corner_cost(self, grip_fraction: Numeric, duration: Numeric) -> Numeric:
        excess = np.maximum(0.0, grip_fraction - self.corner_threshold)
        return CORNER_PENALTY_WEIGHT * excess**2 * duration / self.time_scale

    def rev_cost(self, rpm0: Numeric, rpm1: Numeric, duration: Numeric) -> Numeric:
        """Penalty for revving near the redline, averaged over both ends."""
        redline = self.engine.redline_rpm
        start = self.settings.high_rpm_threshold * redline
        span = max(redline - start, 1.0)
        excess0 = np.maximum(0.0, (rpm0 - start) / span)
        excess1 = np.maximum(0.0, (rpm1 - start) / span)
        return (
            REV_PENALTY_WEIGHT
            * (excess0**2 + excess1**2)
            / 2
            * duration
            / self.time_scale
        )

    def lug_cost(self, rpm: Numeric, load: Numeric, duration: Numeric) -> Numeric:
        """Penalty for wide throttle at low RPM, fading out above idle."""
        idle = self.engine.idle_rpm
        ceiling = self.lug_ceiling
        if ceiling <= idle:
            return np.zeros(np.broadcast(rpm, load, duration).shape)
        closeness = np.clip((ceiling - rpm) / (ceiling - idle), 0.0, 1.0)
        threshold = self.settings.lug_load_threshold
        excess = np.maximum(0.0, load - threshold) / max(1 - threshold, 1e-9)
        return (
            LUG_PENALTY_WEIGHT * (closeness * excess) ** 2 * duration / self.time_scale
        )

    def tip_in(
        self, rpm: Numeric, load: Numeric, flow: Numeric, engaged: Numeric
    ) -> tuple[Numeric, Numeric]:
        """Hesitation cost and extra fuel of opening a closed throttle.

        The delay is a fixed lag plus a number of power cycles (one per two
        revolutions), scaled by the throttle opening. Torque is taken to ramp
        linearly over the delay, so half of it is lost as travel time.
        """
        system = self.engine.fuel_system
        cycles_per_s = np.maximum(rpm, 1.0) / 120
        delay = (system.tip_in_lag_s + system.tip_in_cycles / cycles_per_s) * load
        extra = system.tip_in_enrichment * flow * np.minimum(delay, engaged)
        cost = TIP_IN_WEIGHT * 0.5 * delay / self.time_scale + self.fuel_cost(extra)
        return cost, extra

    def tracking_cost(
        self, v0: Numeric, v1: Numeric, duration: Numeric, band: tuple | None
    ) -> Numeric:
        """Speed-band penalty integrated over a linear speed change."""
        if not band:
            return np.zeros(np.broadcast(v0, v1).shape)
        lower, target, upper = band
        # A missing average (None or NaN) adds no tracking penalty. Its slow
        # and fast edges sit on the band limits, which zeroes that term.
        target = np.asarray(np.nan if target is None else target, dtype=float)
        has_target = np.isfinite(target)
        target = np.where(has_target, target, 0.0)
        # A missing maximum contributes no upper penalty. Substitute the edge's
        # highest speed to keep the penalty arithmetic finite.
        if not np.all(np.isfinite(upper)):
            upper = np.where(
                np.isfinite(upper), upper, np.maximum(target, np.maximum(v0, v1))
            )
        below, below_sq = _positive_moments(lower - v0, lower - v1)
        above, above_sq = _positive_moments(v0 - upper, v1 - upper)
        tolerance = target * self.settings.reference_deadband
        slow = np.where(has_target, target - tolerance, lower)
        fast = np.where(has_target, target + tolerance, upper)
        _, slow_sq = _positive_moments(slow - v0, slow - v1)
        _, fast_sq = _positive_moments(v0 - fast, v1 - fast)
        # Cap the reference deviation at the speed-band limits. Beyond them
        # only the separate minimum/maximum penalties keep increasing.
        reference_sq = np.where(
            slow > lower, slow_sq - below_sq - 2 * (slow - lower) * below, 0
        )
        reference_sq += np.where(
            fast < upper, fast_sq - above_sq - 2 * (upper - fast) * above, 0
        )
        return (
            duration
            / 100
            * (
                self.settings.below_weight * below_sq
                + self.settings.above_weight * above_sq
                + self.settings.reference_weight * np.maximum(0, reference_sq)
            )
        )
