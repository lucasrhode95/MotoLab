"""Distances, directions and curves of a path, and smooth heights along it."""

from collections.abc import Iterable, Sequence
from math import atan2, cos, degrees, radians, sin

import numpy as np

from ..route import Track
from ..units import Numeric
from .web import ImportFailed

EARTH_RADIUS_M = 6_371_000.0
MAX_GRADE = (
    0.15  # Terrain models spike at bridges and tunnels; roads rarely exceed this.
)
# Wind forecasts are 10 m above ground; a rider is about 1 m up. A logarithmic
# profile over open terrain gives roughly 0.6 of the 10 m speed at that height.
WIND_HEIGHT_FACTOR = 0.6


def haversine(lat1: Numeric, lon1: Numeric, lat2: Numeric, lon2: Numeric) -> Numeric:
    """Great-circle distance in metres; arrays broadcast."""
    phi1, phi2 = np.radians(lat1), np.radians(lat2)
    a = (
        np.sin((phi2 - phi1) / 2) ** 2
        + np.cos(phi1) * np.cos(phi2) * np.sin(np.radians(lon2 - lon1) / 2) ** 2
    )
    return 2 * EARTH_RADIUS_M * np.arcsin(np.sqrt(a))


def bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial compass bearing in degrees from the first point to the second."""
    phi1, phi2 = radians(lat1), radians(lat2)
    delta = radians(lon2 - lon1)
    x = sin(delta) * cos(phi2)
    y = cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(delta)
    return degrees(atan2(x, y)) % 360


def resample(
    coordinates: Sequence[tuple[float, float]],
    spacing: float,
    max_points: int | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Points every ``spacing`` metres along a path of (lat, lon) pairs.

    Returns distances along the path, latitudes and longitudes. The last
    point is the path's end. With ``max_points``, a path that needs more
    points gets that many, evenly spaced.
    """
    path = np.asarray(coordinates, dtype=float)
    steps = haversine(path[:-1, 0], path[:-1, 1], path[1:, 0], path[1:, 1])
    along = np.r_[0.0, np.cumsum(steps)]
    total = along[-1]
    count = max(2, int(np.ceil(total / spacing)) + 1)
    if max_points is not None:
        count = min(count, max_points)
    distances = np.r_[np.arange(count - 1) * total / (count - 1), total]
    return (
        distances,
        np.interp(distances, along, path[:, 0]),
        np.interp(distances, along, path[:, 1]),
    )


def _headings(latitudes: np.ndarray, longitudes: np.ndarray) -> np.ndarray:
    """Travel bearing at each sample, from its neighbours."""
    result = []
    for i in range(len(latitudes)):
        a, b = max(0, i - 1), min(len(latitudes) - 1, i + 1)
        result.append(bearing(latitudes[a], longitudes[a], latitudes[b], longitudes[b]))
    return np.array(result)


def smooth_elevation(
    distances: np.ndarray, elevations: np.ndarray, window_m=200.0
) -> np.ndarray:
    """Remove terrain-model noise, then cap the grade at ``MAX_GRADE``.

    A centred moving average over ``window_m`` removes spikes. Grades above
    the cap, typical of bridges and cuttings in terrain data, are limited by
    walking forward and backward from the lowest point.
    """
    spacing = float(np.median(np.diff(distances))) if len(distances) > 1 else 1.0
    width = max(1, int(round(window_m / spacing)))
    if width > 1 and len(elevations) > width:
        kernel = np.ones(width) / width
        padded = np.pad(elevations, width // 2, mode="edge")
        elevations = np.convolve(padded, kernel, mode="valid")[: len(distances)]
    heights = np.array(elevations, dtype=float)
    steps = np.diff(distances)
    for _ in range(3):
        for i in range(1, len(heights)):
            limit = MAX_GRADE * steps[i - 1]
            heights[i] = np.clip(
                heights[i], heights[i - 1] - limit, heights[i - 1] + limit
            )
        for i in range(len(heights) - 2, -1, -1):
            limit = MAX_GRADE * steps[i]
            heights[i] = np.clip(
                heights[i], heights[i + 1] - limit, heights[i + 1] + limit
            )
    return heights


def headwind(
    speed: Numeric, direction_from: Numeric, travel_bearing: Numeric
) -> Numeric:
    """Longitudinal wind at rider height, positive against the rider.

    Meteorological direction is where the wind comes from, so wind from the
    direction of travel opposes the motorcycle.
    """
    angle = np.radians(np.asarray(direction_from) - np.asarray(travel_bearing))
    return WIND_HEIGHT_FACTOR * np.asarray(speed) * np.cos(angle)


def route_track(path: Sequence[tuple[float, float]], total: float) -> Track:
    coordinates = np.asarray(path, dtype=float)
    if len(coordinates) < 2:
        raise ImportFailed(
            "The start and destination resolve to the same road location."
        )
    lat, lon = coordinates.T
    distance = np.r_[0.0, np.cumsum(haversine(lat[:-1], lon[:-1], lat[1:], lon[1:]))]
    if not distance[-1] or total <= 0:
        raise ImportFailed(
            "The start and destination resolve to the same road location."
        )
    keep = np.flatnonzero(np.r_[True, np.diff(distance) > 0])
    if len(keep) > 20_000:
        keep = keep[np.linspace(0, len(keep) - 1, 20_000, dtype=int)]
    return [
        (float(distance[i] / distance[-1] * total), float(lat[i]), float(lon[i]))
        for i in keep
    ]


def estimate_curvature(track: Track) -> Iterable[tuple[float, float]]:
    """Fit local circles over a 20 m window, rather than using vertex angles."""
    distance, latitude, longitude = np.asarray(track).T
    step = max(10.0, distance[-1] / 10000)
    sample = np.r_[np.arange(0, distance[-1], step), distance[-1]]
    x = EARTH_RADIUS_M * np.unwrap(np.radians(longitude)) * cos(radians(latitude[0]))
    y = EARTH_RADIUS_M * np.radians(latitude)
    before, after = np.maximum(0, sample - 10), np.minimum(distance[-1], sample + 10)
    ax = np.interp(sample, distance, x) - np.interp(before, distance, x)
    ay = np.interp(sample, distance, y) - np.interp(before, distance, y)
    bx = np.interp(after, distance, x) - np.interp(sample, distance, x)
    by = np.interp(after, distance, y) - np.interp(sample, distance, y)
    denominator = np.hypot(ax, ay) * np.hypot(bx, by) * np.hypot(ax + bx, ay + by)
    curvature = np.divide(
        2 * abs(ax * by - ay * bx),
        denominator,
        out=np.zeros_like(sample),
        where=denominator > 1e-6,
    )
    curvature = np.where(curvature >= 0.001, np.minimum(curvature, 1), 0)
    # Retain the adjacent zeroes so isolated turns don't bleed into straight roads.
    active = curvature > 0
    keep = active | np.r_[False, active[:-1]] | np.r_[active[1:], False]
    return zip(sample[keep].tolist(), curvature[keep].tolist(), strict=True)
