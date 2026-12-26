"""Full-load torque of an engine, from its catalog figures or measurements."""

from dataclasses import dataclass

import numpy as np

from ..compiled import formula, interpolate
from ..units import POWER_UNITS, RPM_TO_RAD_S, TORQUE_UNITS
from ..vehicles.engine import Engine

CURVE_METHOD = "catalog-parabola-v1"
CURVE_POINTS = 24


def clamp(value: float, lower: float, upper: float) -> float:
    return min(max(value, lower), upper)


@formula
def full_load_torque(
    rpms: np.ndarray,
    torques: np.ndarray,
    max_torque: float,
    max_power: float,
    rpm: float,
) -> float:
    """Torque read off a curve, which no point between two samples may beat."""
    rpm = min(max(rpm, rpms[0]), rpms[-1])
    return min(
        interpolate(rpm, rpms, torques), max_torque, max_power / (rpm * RPM_TO_RAD_S)
    )


@dataclass(frozen=True, slots=True)
class CurvePoint:
    rpm: float
    torque_nm: float
    source: str


@dataclass(frozen=True, slots=True)
class TorqueCurve:
    points: tuple[CurvePoint, ...]
    max_torque_nm: float
    max_power_w: float
    method: str = CURVE_METHOD

    def at(self, rpm: float) -> float:
        """Full-load torque, held at the end values outside the curve."""
        rpms, torques = np.array([(p.rpm, p.torque_nm) for p in self.points]).T.copy()
        return full_load_torque(
            rpms, torques, self.max_torque_nm, self.max_power_w, float(rpm)
        )


def _below_peak_power(
    rpm: float, engine: Engine, peak_rpm: float, peak_torque: float, torque: float
) -> float:
    """Full-load torque between idle and peak power, from the catalog peaks.

    A parabola with its top at peak torque passes through the torque at peak
    power. Far below its peak a tuned engine holds up better than that, so the
    curve stays above a line from ``idle_torque_share`` of the peak at idle.
    """
    parabola = peak_torque
    if engine.peak_power.rpm > peak_rpm:
        away = (rpm - peak_rpm) / (engine.peak_power.rpm - peak_rpm)
        parabola -= (peak_torque - torque) * away**2
    if rpm >= peak_rpm:
        return parabola
    line = peak_torque * (
        1
        - (1 - engine.catalog_curve.idle_torque_share)
        * (peak_rpm - rpm)
        / max(peak_rpm - engine.idle_rpm, 1)
    )
    return max(parabola, line)


def estimate_curve(engine: Engine) -> TorqueCurve:
    if engine.redline_rpm <= engine.idle_rpm:
        raise ValueError("Maximum RPM must exceed idle RPM")
    power, peak = engine.peak_power, engine.peak_torque
    if (power is None) != (peak is None):
        raise ValueError(
            "Enter both catalog peaks or a full-range crankshaft sample series"
        )
    points, shape = {}, engine.catalog_curve

    def add(rpm: float, torque: float, source: str) -> None:
        if not engine.idle_rpm <= rpm <= engine.redline_rpm:
            raise ValueError(
                f"Crankshaft sample at {rpm:g} RPM is outside the operating range"
            )
        if rpm in points:
            if abs(torque / points[rpm].torque_nm - 1) > 0.01:
                raise ValueError(f"Conflicting crankshaft samples at {rpm:g} RPM")
            return
        points[rpm] = CurvePoint(rpm, torque, source)

    if peak and power:
        catalog_power = power.value * POWER_UNITS[power.unit]
        catalog_torque = peak.value * TORQUE_UNITS[peak.unit]
        at_peak_power = catalog_power / (power.rpm * RPM_TO_RAD_S)
        add(peak.rpm, catalog_torque, "catalog torque")
        add(power.rpm, at_peak_power, "catalog power")
    for sample in engine.samples:
        add(sample.rpm, sample.torque, "supplied crankshaft sample")
    if peak and power:
        for point in points.values():
            if point.torque_nm > catalog_torque * 1.01 or (
                point.torque_nm * point.rpm * RPM_TO_RAD_S > catalog_power * 1.01
            ):
                raise ValueError(
                    f"Crankshaft data at {point.rpm:g} RPM exceeds a catalog peak"
                )
        points.setdefault(
            engine.redline_rpm,
            CurvePoint(
                engine.redline_rpm,
                min(
                    shape.redline_torque_share * catalog_torque,
                    shape.redline_power_share
                    * catalog_power
                    / (engine.redline_rpm * RPM_TO_RAD_S),
                ),
                "inferred",
            ),
        )
        # Samples replace the estimate over the range they cover.
        measured = [sample.rpm for sample in engine.samples]
        for rpm in np.linspace(engine.idle_rpm, power.rpm, CURVE_POINTS):
            if not measured or not min(measured) <= rpm <= max(measured):
                torque = min(
                    _below_peak_power(
                        float(rpm), engine, peak.rpm, catalog_torque, at_peak_power
                    ),
                    catalog_power / (rpm * RPM_TO_RAD_S),
                )
                points.setdefault(
                    float(rpm), CurvePoint(float(rpm), torque, "inferred")
                )
    elif engine.idle_rpm not in points or engine.redline_rpm not in points:
        raise ValueError(
            "A sample-only curve needs measurements at idle RPM and maximum RPM"
        )
    ordered = tuple(points[rpm] for rpm in sorted(points))
    max_torque = max(point.torque_nm for point in ordered)
    max_power = max(point.torque_nm * point.rpm * RPM_TO_RAD_S for point in ordered)
    if not peak:
        # Linear torque makes power quadratic. Preserve its interior peak for sample-only maps.
        for a, b in zip(ordered, ordered[1:]):
            slope = (b.torque_nm - a.torque_nm) / (b.rpm - a.rpm)
            if slope < 0:
                apex = clamp((a.rpm - a.torque_nm / slope) / 2, a.rpm, b.rpm)
                power_at_apex = (
                    apex * (a.torque_nm + slope * (apex - a.rpm)) * RPM_TO_RAD_S
                )
                max_power = max(max_power, power_at_apex)
    return TorqueCurve(ordered, max_torque, max_power)


def rated_rpm(engine: Engine, curve: TorqueCurve) -> float:
    """Engine speed of peak power, from the catalog or else the curve."""
    if engine.peak_power:
        return engine.peak_power.rpm
    return max(curve.points, key=lambda point: point.torque_nm * point.rpm).rpm
