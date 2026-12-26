"""Build a Motor Lab route from a start and a destination on the map.

Providers fill in what the route model needs, and nothing downstream knows
where the data came from:

- OSRM (OpenStreetMap routing) gives the road path and a typical speed for
  every road segment, adjusted where the speed limit is known.
- Overpass gives traffic controls and mapped speed limits on the route.
- Open-Meteo gives terrain elevation (Copernicus DEM) and the weather
  forecast: temperature, surface pressure and wind.

The result is ordinary route JSON plus the raw provider responses, which
the caller stores locally for provenance and reuse.
"""

from collections.abc import Callable, Sequence
from datetime import datetime, timedelta, timezone
from math import ceil
from typing import Any

import numpy as np

from ..route import Route
from .geometry import (
    _headings,
    estimate_curvature,
    headwind,
    resample,
    route_track,
    smooth_elevation,
)
from .osrm import join_legs, osrm_route, requested_path, usual_pace
from .overpass import (
    fetch_overpass,
    limit_targets,
    mapped_speed_limits,
    route_events,
    speed_bands,
)
from .places import Place, Stop, stop_places
from .web import (
    Fetch,
    ImportFailed,
    ImportProgress,
    fetch_json,
    fetch_patiently,
    ignore_progress,
)

ELEVATION_URL = "https://api.open-meteo.com/v1/elevation"
FORECAST_URL = "https://api.open-meteo.com/v1/forecast"
# Stops and route events this close are one place, and a stop this close to an
# end of the route or to another stop leaves no road to drive between them.
MIN_STOP_SPACING_M = 20.0
ELEVATION_BATCH = 100  # Open-Meteo accepts up to 100 points per elevation call.
# Copernicus DEM cells are about 90 m, so denser elevation samples add calls,
# not detail. Route points between samples are interpolated.
ELEVATION_SPACING_M = 90.0
# Routes longer than this many samples at ELEVATION_SPACING_M (270 km) get this
# many, spread evenly. That is five minutes of Open-Meteo's budget.
ELEVATION_MAX_POINTS = 3000
WEATHER_SPACING_M = 3000.0
ATTRIBUTION = (
    "Route © OpenStreetMap contributors via OSRM. Elevation and weather: "
    "Open-Meteo (CC BY 4.0)."
)


def _with_stops(
    events: list[dict[str, Any]], boundaries: np.ndarray, stops: Sequence[Stop]
) -> list[dict[str, Any]]:
    """Replace route events next to a halting stop with the stop itself.

    A pass-through stop (zero wait) adds no event and keeps the ones beside it.
    """
    halting = [
        (number, float(at), stop)
        for number, (at, stop) in enumerate(zip(boundaries, stops), 1)
        if stop.wait_s > 0
    ]
    kept = [
        event
        for event in events
        if all(
            abs(event["distance_m"] - at) > MIN_STOP_SPACING_M for _, at, _ in halting
        )
    ]
    halts = [
        {
            "distance_m": round(at, 2),
            "kind": "stop_sign",
            "wait_s": stop.wait_s,
            "source": f"stop {number}",
        }
        for number, at, stop in halting
    ]
    return sorted(kept + halts, key=lambda event: event["distance_m"])


def _check_stop_spacing(boundaries: np.ndarray, total: float) -> None:
    """Refuse stops too close to each other or to an end of the route."""
    marks = [0.0, *map(float, boundaries), total]
    names = ["the start", *(f"stop {n}" for n in range(1, len(boundaries) + 1))]
    names.append("the destination")
    for number in range(1, len(marks) - 1):
        for other in (number - 1, number + 1):
            if abs(marks[number] - marks[other]) < MIN_STOP_SPACING_M:
                raise ImportFailed(
                    f"Stop {number} is less than {MIN_STOP_SPACING_M:g} m "
                    f"from {names[other]}."
                )


def import_route(
    start: Place,
    end: Place,
    *,
    stops: Sequence[Stop] = (),
    departure: datetime | None = None,
    name: str | None = None,
    min_speed_fraction=0.5,
    usual_speed_fraction=0.85,
    spacing_m=50.0,
    fetch: Fetch = fetch_json,
    overpass_provider: Callable[[Sequence[int]], dict[str, Any]] | None = None,
    cached_overpass: Callable[[dict[str, Any]], tuple[str, dict[str, Any]] | None]
    | None = None,
    progress: ImportProgress | None = None,
) -> tuple[Route, dict[str, Any]]:
    """Build route JSON and the raw provider responses for a trip.

    ``departure`` is a timezone-aware datetime that selects the forecast hour
    along the route; weather is skipped when it is None. ``min_speed_fraction``
    is saved on the route as the share of a mapped limit used as its minimum,
    and ``usual_speed_fraction`` as the share traffic usually drives at.
    ``progress`` receives each step's key, completed and total work and an
    optional note. The trip halts at each of ``stops`` for its ``wait_s`` and
    drives on.
    """
    report = progress or ignore_progress
    raw = {
        "providers": ATTRIBUTION,
        "fetched_at": datetime.now(timezone.utc).isoformat(),
    }
    report("route")
    via = stop_places(stops)
    osrm = (
        requested_path(start, end, via)
        if fetch is fetch_json
        else osrm_route(start, end, fetch, via)
    )
    raw["osrm"] = osrm
    best = osrm["routes"][0]
    path = [(lat, lon) for lon, lat in best["geometry"]["coordinates"]]
    if len(best["legs"]) != len(stops) + 1:
        raise ImportFailed("OSRM did not return one leg per stop.")
    annotation = join_legs(best["legs"])
    segment_ends = np.r_[0.0, np.cumsum(annotation["distance"])]
    boundaries = np.cumsum(
        [sum(leg["annotation"]["distance"]) for leg in best["legs"]]
    )[:-1]
    _check_stop_spacing(boundaries, float(segment_ends[-1]))
    events = []
    speed_limits = [{"distance_m": 0.0, "max_speed_mps": None}]
    osm_status = "unavailable"
    node_ids = annotation.get("nodes") or []
    if node_ids and len(node_ids) == len(annotation["distance"]) + 1:

        def notify(text: str) -> None:
            report("map", note=text)

        provider = (
            (lambda ids: fetch_overpass(ids, notify))
            if overpass_provider is None
            else overpass_provider
        )
        try:
            replies = []
            chunks = ceil(len(node_ids) / 3000)
            report("map", 0, chunks)
            for chunk in range(chunks):
                first = chunk * 3000
                replies.append(provider(node_ids[first : first + 3000]))
                report("map", chunk + 1, chunks)
            overpass = {
                "elements": list(
                    {
                        (item["type"], item["id"]): item
                        for reply in replies
                        for item in reply.get("elements", [])
                    }.values()
                )
            }
            events = route_events(annotation, overpass)
            speed_limits = mapped_speed_limits(annotation, overpass)
            raw["overpass"] = overpass
            osm_status = "live"
        except (ImportFailed, KeyError, TypeError, ValueError) as error:
            raw["event_import_warning"] = str(error)
            cached = cached_overpass(annotation) if cached_overpass else None
            if cached is not None:
                key, overpass = cached
                events = route_events(annotation, overpass)
                speed_limits = mapped_speed_limits(annotation, overpass)
                raw["overpass"] = overpass
                raw["overpass_cached_from"] = key
                raw["event_import_warning"] = (
                    "Live OpenStreetMap lookup failed. Map data was restored from a previous import of the same route."
                )
                osm_status = "cached"
    else:
        raw["event_import_warning"] = (
            "OSRM did not provide enough node IDs to import route events or speed limits."
        )

    pace = usual_pace(segment_ends, speed_limits, usual_speed_fraction)
    segment_speeds = np.asarray(annotation["speed"], dtype=float) * pace
    segment_times = np.r_[0.0, np.cumsum(annotation["duration"] / pace)]
    events = _with_stops(events, boundaries, stops)
    track = route_track(path, round(float(segment_ends[-1]), 2))

    distances, latitudes, longitudes = resample(path, spacing_m)
    # Rescale to the router's own distance so speeds and times line up.
    distances = distances * segment_ends[-1] / distances[-1]
    total = float(distances[-1])
    if total > 1_000_000:
        raise ImportFailed("Routes longer than 1,000 km are not supported.")

    sampled, sample_latitudes, sample_longitudes = resample(
        path, ELEVATION_SPACING_M, ELEVATION_MAX_POINTS
    )
    sampled = sampled * segment_ends[-1] / sampled[-1]
    elevation = []
    batches = ceil(len(sampled) / ELEVATION_BATCH)
    report("elevation", 0, batches)
    for batch, first in enumerate(range(0, len(sampled), ELEVATION_BATCH)):
        chunk = slice(first, first + ELEVATION_BATCH)
        reply = fetch_patiently(
            fetch,
            ELEVATION_URL,
            {
                "latitude": ",".join(f"{x:.6f}" for x in sample_latitudes[chunk]),
                "longitude": ",".join(f"{x:.6f}" for x in sample_longitudes[chunk]),
            },
            lambda text: report("elevation", note=text),
        )
        if reply.get("error"):
            raise ImportFailed(f"Open-Meteo elevation: {reply.get('reason')}")
        elevation += reply["elevation"]
        report("elevation", batch + 1, batches)
    raw["elevation"] = elevation
    heights = smooth_elevation(
        distances,
        np.interp(distances, sampled, np.asarray(elevation, dtype=float)),
    )

    fields = {float(d): {} for d in distances}
    for d, h in zip(distances, heights, strict=True):
        fields[float(d)]["elevation_m"] = round(float(h), 2)

    for d, curvature in estimate_curvature(track):
        fields.setdefault(d, {})["curvature_per_m"] = curvature

    bands = speed_bands(segment_ends, segment_speeds)
    for begin, average in bands:
        fields.setdefault(begin, {})["reference_speed_mps"] = average
    for distance, values in limit_targets(speed_limits, min_speed_fraction).items():
        fields.setdefault(distance, {}).update(values)

    if departure is not None:
        report("weather")
        previous_condition = None
        weather_points = np.unique(np.r_[np.arange(0, total, WEATHER_SPACING_M), total])
        idx = [int(np.argmin(abs(distances - d))) for d in weather_points]
        travel = _headings(latitudes, longitudes)
        days = max(1, (departure.date() - datetime.now(timezone.utc).date()).days + 2)
        forecast = fetch_patiently(
            fetch,
            FORECAST_URL,
            {
                "latitude": ",".join(f"{latitudes[i]:.5f}" for i in idx),
                "longitude": ",".join(f"{longitudes[i]:.5f}" for i in idx),
                "hourly": "temperature_2m,pressure_msl,wind_speed_10m,wind_direction_10m,rain,showers",
                "wind_speed_unit": "ms",
                "timezone": "UTC",
                "forecast_days": min(16, days),
                "past_days": 1,
            },
            lambda text: report("weather", note=text),
        )
        forecasts = forecast if isinstance(forecast, list) else [forecast]
        if any(item.get("error") for item in forecasts):
            raise ImportFailed(f"Open-Meteo forecast: {forecasts[0].get('reason')}")
        raw["weather"] = forecast
        for i, item in zip(idx, forecasts, strict=True):
            # Hour at which the motorcycle reaches this point, from routing times.
            eta = departure + timedelta(
                seconds=float(np.interp(distances[i], segment_ends, segment_times))
            )
            hours = [
                datetime.fromisoformat(t).replace(tzinfo=timezone.utc)
                for t in item["hourly"]["time"]
            ]
            offsets = np.array([(h - eta).total_seconds() for h in hours])
            if offsets.min() > 3600 or offsets.max() < -3600:
                raise ImportFailed("The departure time is outside the forecast range.")
            hour = int(np.argmin(abs(offsets)))
            values = item["hourly"]
            rain, showers = values.get("rain"), values.get("showers")
            if (
                rain is not None
                and showers is not None
                and rain[hour] is not None
                and showers[hour] is not None
            ):
                # A forecast value is the accumulation for the hour ending at its timestamp.
                wet = [
                    offset
                    for offset, a, b in zip(offsets, rain, showers, strict=True)
                    if offset < 3600
                    and a is not None
                    and b is not None
                    and a + b >= 0.1
                ]
                # A stretch is wet after any forecast rain; its age lets the
                # simulation dry it. Only changes become points.
                condition = (
                    {
                        "road_condition": "wet",
                        "rain_age_hours": round(
                            min(168.0, max(0.0, -max(wet) / 3600)), 2
                        ),
                    }
                    if wet
                    else {"road_condition": "dry"}
                )
                if condition != previous_condition:
                    fields[float(distances[i])].update(condition)
                    previous_condition = condition
            fields[float(distances[i])].update(
                temperature_k=round(values["temperature_2m"][hour] + 273.15, 2),
                sea_level_pressure_pa=round(values["pressure_msl"][hour] * 100, 1),
                headwind_mps=round(
                    float(
                        headwind(
                            values["wind_speed_10m"][hour],
                            values["wind_direction_10m"][hour],
                            travel[i],
                        )
                    ),
                    2,
                ),
            )

    rounded_fields = {}
    for distance, values in sorted(fields.items()):
        rounded_fields.setdefault(round(distance, 2), {}).update(values)
    points = [
        {"distance_m": distance, **values}
        for distance, values in rounded_fields.items()
        if values
    ]
    first, last = points[0], points[-1]
    first["distance_m"], last["distance_m"] = 0.0, round(total, 2)
    report("assemble")
    route = Route.model_validate(
        {
            "schema_version": 1,
            "name": name,
            "length_m": round(total, 2),
            "source": ATTRIBUTION,
            "track": track,
            "defaults": {},
            "points": points,
            "events": events,
            "waypoints": [
                {"distance_m": round(float(at), 2), "wait_s": stop.wait_s}
                for at, stop in zip(boundaries, stops)
            ],
            "osm_data_status": osm_status,
            "min_speed_fraction": min_speed_fraction,
            "usual_speed_fraction": usual_speed_fraction,
        }
    )
    raw["request"] = {
        "start": [start.latitude, start.longitude],
        "end": [end.latitude, end.longitude],
        "stops": [[stop.latitude, stop.longitude, stop.wait_s] for stop in stops],
        "departure": departure.isoformat() if departure else None,
        "min_speed_fraction": min_speed_fraction,
        "usual_speed_fraction": usual_speed_fraction,
        "spacing_m": spacing_m,
    }
    return route, raw
