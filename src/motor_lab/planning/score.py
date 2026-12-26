"""What a plan is scored on: time, fuel, and riding nobody would enjoy."""

from math import isfinite
from typing import NamedTuple

from ..compiled import formula
from ..physics.torque_curve import TorqueCurve, rated_rpm
from ..settings import Settings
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


class Score(NamedTuple):
    """Turns seconds, fuel and rough riding into one number to minimise."""

    time_scale: float
    fuel_scale: float
    time_weight: float
    fuel_weight: float
    brake_threshold: float
    corner_threshold: float
    shift_cost: float
    clutch_cost: float
    # Engine speeds between which the penalties for revving and lugging grow.
    rev_start: float
    redline: float
    idle: float
    lug_ceiling: float
    lug_load_threshold: float
    tip_in_lag_s: float
    tip_in_cycles: float
    tip_in_enrichment: float
    below_weight: float
    above_weight: float
    reference_weight: float
    reference_deadband: float


def score_for(
    length_m: float, vehicle: Vehicle, settings: Settings, curve: TorqueCurve
) -> Score:
    engine, system = vehicle.engine, vehicle.engine.fuel_system
    time_scale = length_m / 14
    fuel_scale = length_m * 0.000025 * vehicle.fuel.density_kg_l
    fuel_weight, time_weight = {
        "economy": (1.0, 0.0),
        "performance": (0.0, 1.0),
        "balanced": (settings.fuel_weight, 1 - settings.fuel_weight),
    }[settings.objective]
    brake, corner = settings.brake_threshold, settings.corner_threshold
    fraction = settings.lug_ceiling_fraction
    if fraction is None:
        fraction = system.lug_ceiling_fraction
    idle = engine.idle_rpm
    # One clutch cycle after a declutched glide: effort and wear.
    clutch_fuel = settings.clutch_penalty_ml / 1000 * vehicle.fuel.density_kg_l
    figures = Score(
        time_scale=time_scale,
        fuel_scale=fuel_scale,
        time_weight=time_weight,
        fuel_weight=fuel_weight,
        brake_threshold=BRAKE_THRESHOLDS[settings.objective]
        if brake is None
        else brake,
        corner_threshold=CORNER_THRESHOLDS[settings.objective]
        if corner is None
        else corner,
        shift_cost=SHIFT_COST_S / time_scale,
        clutch_cost=clutch_fuel / fuel_scale,
        rev_start=settings.high_rpm_threshold * engine.redline_rpm,
        redline=engine.redline_rpm,
        idle=idle,
        lug_ceiling=idle + fraction * max(0.0, rated_rpm(engine, curve) - idle),
        lug_load_threshold=settings.lug_load_threshold,
        tip_in_lag_s=system.tip_in_lag_s,
        tip_in_cycles=system.tip_in_cycles,
        tip_in_enrichment=system.tip_in_enrichment,
        below_weight=settings.below_weight,
        above_weight=settings.above_weight,
        reference_weight=settings.reference_weight,
        reference_deadband=settings.reference_deadband,
    )
    # Some defaults are whole numbers. One type means one compilation.
    return Score(*map(float, figures))


@formula
def time_cost(score: Score, seconds: float, tracking: float) -> float:
    """Cost of travel time, with that of missing the speed targets."""
    return (tracking + score.time_weight * seconds) / score.time_scale


@formula
def fuel_cost(score: Score, fuel_kg: float) -> float:
    return score.fuel_weight * fuel_kg / score.fuel_scale


@formula
def brake_cost(score: Score, force: float, capacity: float, duration: float) -> float:
    excess = max(0.0, force / capacity - score.brake_threshold)
    return BRAKE_PENALTY_WEIGHT * excess**2 * duration / score.time_scale


@formula
def corner_cost(score: Score, grip_fraction: float, duration: float) -> float:
    excess = max(0.0, grip_fraction - score.corner_threshold)
    return CORNER_PENALTY_WEIGHT * excess**2 * duration / score.time_scale


@formula
def rev_cost(score: Score, rpm0: float, rpm1: float, duration: float) -> float:
    """Penalty for revving near the redline, averaged over both ends."""
    span = max(score.redline - score.rev_start, 1.0)
    excess0 = max(0.0, (rpm0 - score.rev_start) / span)
    excess1 = max(0.0, (rpm1 - score.rev_start) / span)
    mean_square = (excess0**2 + excess1**2) / 2
    return REV_PENALTY_WEIGHT * mean_square * duration / score.time_scale


@formula
def lug_cost(score: Score, rpm: float, load: float, duration: float) -> float:
    """Penalty for wide throttle at low RPM, fading out above idle."""
    if rpm >= score.lug_ceiling or score.lug_ceiling <= score.idle:
        return 0.0
    closeness = min((score.lug_ceiling - rpm) / (score.lug_ceiling - score.idle), 1.0)
    threshold = score.lug_load_threshold
    excess = max(0.0, load - threshold) / max(1 - threshold, 1e-9)
    return LUG_PENALTY_WEIGHT * (closeness * excess) ** 2 * duration / score.time_scale


@formula
def tip_in(
    score: Score, rpm: float, load: float, flow: float, engaged: float
) -> tuple[float, float]:
    """Hesitation cost and extra fuel of opening a closed throttle.

    The delay is a fixed lag plus a number of power cycles (one per two
    revolutions), scaled by the throttle opening. Torque is taken to ramp
    linearly over the delay, so half of it is lost as travel time.
    """
    cycles_per_s = max(rpm, 1.0) / 120
    delay = (score.tip_in_lag_s + score.tip_in_cycles / cycles_per_s) * load
    extra = score.tip_in_enrichment * flow * min(delay, engaged)
    cost = TIP_IN_WEIGHT * 0.5 * delay / score.time_scale + fuel_cost(score, extra)
    return cost, extra


@formula
def _positive_moments(a: float, b: float) -> tuple[float, float]:
    """Mean and mean square of the positive part of a linear interval."""
    low, high = min(a, b), max(a, b)
    if high <= 0:
        return 0.0, 0.0
    first = max(low, 0.0)
    portion = high / (high - low) if low < 0 else 1.0
    return (
        portion * (first + high) / 2,
        portion * (first**2 + first * high + high**2) / 3,
    )


@formula
def tracking_cost(
    score: Score,
    v0: float,
    v1: float,
    duration: float,
    lower: float,
    target: float,
    upper: float,
) -> float:
    """Speed-band penalty integrated over a linear speed change.

    NaN marks a missing average, and an infinite or NaN ``upper`` a missing
    maximum. Neither then adds to the penalty.
    """
    has_target = isfinite(target)
    if not isfinite(upper):
        # The edge's highest speed keeps the arithmetic finite.
        upper = max(target if has_target else 0.0, v0, v1)
    below, below_sq = _positive_moments(lower - v0, lower - v1)
    above, above_sq = _positive_moments(v0 - upper, v1 - upper)
    reference_sq = 0.0
    if has_target:
        # Cap the reference deviation at the speed-band limits. Beyond them
        # only the separate minimum/maximum penalties keep increasing.
        tolerance = target * score.reference_deadband
        slow, fast = target - tolerance, target + tolerance
        if slow > lower:
            _, slow_sq = _positive_moments(slow - v0, slow - v1)
            reference_sq += slow_sq - below_sq - 2 * (slow - lower) * below
        if fast < upper:
            _, fast_sq = _positive_moments(v0 - fast, v1 - fast)
            reference_sq += fast_sq - above_sq - 2 * (upper - fast) * above
    return (
        duration
        / 100
        * (
            score.below_weight * below_sq
            + score.above_weight * above_sq
            + score.reference_weight * max(0.0, reference_sq)
        )
    )
