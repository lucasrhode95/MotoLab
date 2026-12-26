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

import json
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from functools import lru_cache
from math import atan2, ceil, cos, degrees, radians, sin
from re import DOTALL, IGNORECASE, fullmatch, search
from time import sleep
from typing import Any, Protocol
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import Request, urlopen

import numpy as np

from .domain import Numeric, Route, Track

OSRM_URL = "https://router.project-osrm.org/route/v1/driving/"
# Public Overpass servers, tried in order with their query timeouts in seconds.
# Each one fails on its own from time to time: overloaded, or a broken database
# that answers with an HTML error page.
OVERPASS_SERVERS = (
    ("https://overpass-api.de/api/interpreter", 25),
    ("https://maps.mail.ru/osm/tools/overpass/api/interpreter", 45),
    ("https://overpass.private.coffee/api/interpreter", 45),
)
# HTTP statuses that may pass on another server or later.
OVERPASS_RETRY_STATUSES = (408, 429, 500, 502, 503, 504)
ELEVATION_URL = "https://api.open-meteo.com/v1/elevation"
FORECAST_URL = "https://api.open-meteo.com/v1/forecast"
GEOCODER_URL = "https://photon.komoot.io/api/"
USER_AGENT = "Motor Lab route import"
# Stops and route events this close are one place, and a stop this close to an
# end of the route or to another stop leaves no road to drive between them.
MIN_STOP_SPACING_M = 20.0
EARTH_RADIUS_M = 6_371_000.0
ELEVATION_BATCH = 100  # Open-Meteo accepts up to 100 points per elevation call.
# Copernicus DEM cells are about 90 m, so denser elevation samples add calls,
# not detail. Route points between samples are interpolated.
ELEVATION_SPACING_M = 90.0
# Routes longer than this many samples at ELEVATION_SPACING_M (270 km) get this
# many, spread evenly. That is five minutes of Open-Meteo's budget.
ELEVATION_MAX_POINTS = 3000
# Open-Meteo weighs a call by its number of points and allows 600 per minute, so
# a long route exceeds the minute's budget. The budget refills a minute later.
RATE_LIMIT_WAIT_S = 61
RATE_LIMIT_RETRIES = 3
WEATHER_SPACING_M = 3000.0
SPEED_SPACING_M = 400.0  # Shortest stretch with its own speed band.
OSRM_LIMIT_SHARE = 0.8  # OSRM drives at this share of a mapped limit.
MAX_GRADE = (
    0.15  # Terrain models spike at bridges and tunnels; roads rarely exceed this.
)
# Wind forecasts are 10 m above ground; a rider is about 1 m up. A logarithmic
# profile over open terrain gives roughly 0.6 of the 10 m speed at that height.
WIND_HEIGHT_FACTOR = 0.6
ATTRIBUTION = (
    "Route © OpenStreetMap contributors via OSRM. Elevation and weather: "
    "Open-Meteo (CC BY 4.0)."
)


Fetch = Callable[[str, dict[str, Any]], Any]


class ImportProgress(Protocol):
    """Called with an import step, its work done and total, and a note."""

    def __call__(
        self,
        step: str,
        done: int | None = None,
        total: int | None = None,
        note: str | None = None,
    ) -> None: ...


class ImportFailed(ValueError):
    """A provider could not supply the route data."""


class RateLimited(ImportFailed):
    """A provider refused the request because too many came in too fast."""


def _ignore_progress(
    step: str,
    done: int | None = None,
    total: int | None = None,
    note: str | None = None,
) -> None:
    """Default import progress callback that does nothing."""


def fetch_json(url: str, params: dict[str, Any]) -> Any:
    """GET a JSON document, raising ImportFailed with the provider's reason."""
    request = Request(f"{url}?{urlencode(params)}", headers={"User-Agent": USER_AGENT})
    try:
        with urlopen(request, timeout=30) as response:
            return json.load(response)
    except HTTPError as error:
        try:
            reason = json.load(error).get("reason") or error.reason
        except (ValueError, AttributeError):
            reason = error.reason
        failure = RateLimited if error.code == 429 else ImportFailed
        raise failure(f"{url.split('/')[2]} refused the request: {reason}") from error
    except (URLError, TimeoutError) as error:
        raise ImportFailed(
            f"{url.split('/')[2]} could not be reached: {error}"
        ) from error


def _fetch_patiently(
    fetch: Fetch, url: str, params: dict[str, Any], notify: Callable[[str], None]
) -> Any:
    """Fetch, waiting out a provider's rate limit a few times before failing."""
    for attempt in range(RATE_LIMIT_RETRIES + 1):
        try:
            reply = fetch(url, params)
        except RateLimited as error:
            # Waiting a few minutes does not bring back an hourly or daily quota.
            used_up = any(quota in str(error) for quota in ("Hourly", "Daily"))
            if used_up or attempt == RATE_LIMIT_RETRIES:
                raise
            # Count down each second so the wait shows progress.
            for left in range(RATE_LIMIT_WAIT_S, 0, -1):
                notify(
                    f"{urlsplit(url).hostname} rate limit reached. "
                    f"Retrying in {left} s."
                )
                sleep(1)
        else:
            if attempt:
                notify("")
            return reply


@dataclass(frozen=True)
class Place:
    latitude: float
    longitude: float


@dataclass(frozen=True)
class Stop(Place):
    """An intermediate stop: the trip halts here for ``wait_s`` and drives on.

    A zero wait passes through without halting; it only steers the road path.
    """

    wait_s: float


# Decimal degrees as Google Maps copies them: "-25.59629, -49.40125". Both
# numbers need decimals, so "Rua 25, 49" stays an address.
COORDINATE_PAIR = r"\(?\s*([+-]?\d{1,3}\.\d+)\s*[,;\s]\s*([+-]?\d{1,3}\.\d+)\s*\)?"
# Degrees, minutes and seconds as a Google Maps place page shows them:
# 25°34'39.3"S 49°23'43.4"W. The hemisphere letter is required.
DEGREES = r"(\d{1,3})\s*°\s*(\d{1,2})\s*['′]\s*(\d{1,2}(?:\.\d+)?)\s*[\"″]\s*([NSEW])"
DEGREES_PAIR = rf"{DEGREES}\s*[,;\s]\s*{DEGREES}"


def _degrees_to_decimal(
    degrees: str, minutes: str, seconds: str, hemisphere: str
) -> float | None:
    """Signed decimal degrees, or ``None`` when minutes or seconds reach 60."""
    if int(minutes) >= 60 or float(seconds) >= 60:
        return None
    value = int(degrees) + int(minutes) / 60 + float(seconds) / 3600
    return -value if hemisphere.upper() in "SW" else value


def _pasted_coordinates(query: str) -> dict[str, Any] | None:
    """The position in a pasted latitude, longitude pair, or ``None``."""
    text = query.strip()
    pair = fullmatch(COORDINATE_PAIR, text)
    if pair is not None:
        latitude, longitude = float(pair[1]), float(pair[2])
    else:
        dms = fullmatch(DEGREES_PAIR, text, IGNORECASE)
        if dms is None:
            return None
        first, second = dms.groups()[:4], dms.groups()[4:]
        # The hemisphere letters say which half is the latitude.
        if first[3].upper() in "EW" and second[3].upper() in "NS":
            first, second = second, first
        if first[3].upper() not in "NS" or second[3].upper() not in "EW":
            return None
        latitude, longitude = _degrees_to_decimal(*first), _degrees_to_decimal(*second)
        if latitude is None or longitude is None:
            return None
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        return None
    return {
        "label": f"{latitude:.5f}, {longitude:.5f}",
        "lat": latitude,
        "lng": longitude,
    }


@lru_cache(maxsize=128)
def search_places(query: str, near: Place | None) -> list[dict[str, Any]]:
    """Return readable addresses from Photon in Motor Lab coordinate order.

    A pasted coordinate pair is its own answer and never reaches the geocoder.
    """
    pasted = _pasted_coordinates(query)
    if pasted is not None:
        return [pasted]
    params = {"q": query, "limit": 5}
    if near is not None:
        params.update(lat=near.latitude, lon=near.longitude)
    reply = fetch_json(GEOCODER_URL, params)
    try:
        matches = []
        for feature in reply["features"]:
            longitude, latitude = feature["geometry"]["coordinates"]
            if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
                continue
            fields = feature["properties"]
            street = " ".join(
                str(fields[field])
                for field in ("street", "housenumber")
                if fields.get(field)
            )
            parts = [
                fields.get("name"),
                street,
                fields.get("district"),
                fields.get("city"),
                fields.get("county"),
                fields.get("state"),
                fields.get("postcode"),
                fields.get("country"),
            ]
            label = ", ".join(dict.fromkeys(str(part) for part in parts if part))
            if label:
                matches.append({"label": label, "lat": latitude, "lng": longitude})
        return matches
    except (KeyError, TypeError, ValueError) as error:
        raise ImportFailed("Address search returned an unreadable response.") from error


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


def usual_pace(
    segment_ends: np.ndarray,
    speed_limits: list[dict[str, Any]],
    usual_speed_fraction: float,
) -> np.ndarray:
    """How much faster than OSRM traffic usually drives, for each segment.

    Without a mapped limit, OSRM guesses a speed from the type of road. That
    guess is not a share of a limit, so it stays.
    """
    starts = [entry["distance_m"] for entry in speed_limits]
    known = np.array([entry["max_speed_mps"] is not None for entry in speed_limits])
    middles = (segment_ends[:-1] + segment_ends[1:]) / 2
    return np.where(
        known[np.searchsorted(starts, middles, side="right") - 1],
        usual_speed_fraction / OSRM_LIMIT_SHARE,
        1.0,
    )


def speed_bands(distances: np.ndarray, speeds: np.ndarray) -> list[tuple[float, float]]:
    """Piecewise-constant (start distance, average speed) from segment speeds.

    Speeds are averaged over stretches of ``SPEED_SPACING_M`` and merged where
    neighbours agree.
    """
    bands, start = [], 0.0
    total = distances[-1]
    while start < total - 1e-6:
        end = min(total, start + SPEED_SPACING_M)
        if total - end < SPEED_SPACING_M / 2:
            end = total
        inside = (distances[:-1] < end) & (distances[1:] > start)
        lengths = np.minimum(distances[1:], end) - np.maximum(distances[:-1], start)
        weights = np.where(inside & np.isfinite(speeds) & (speeds > 0), lengths, 0)
        if weights.sum():
            mean = float(
                np.dot(np.where(weights > 0, speeds, 0), weights) / weights.sum()
            )
            if not bands or abs(bands[-1][1] - mean) > 1e-9:
                bands.append((start if bands else 0.0, mean))
        start = end
    return bands


def join_legs(legs: list[dict[str, Any]]) -> dict[str, Any]:
    """One annotation for the legs of a route through stops.

    OSRM ends a leg at the stop and starts the next one there, repeating the
    road segment that holds it. A repeated segment is merged into one, so the
    node ids stay one chain with a distance between each pair.
    """
    annotations = [leg["annotation"] for leg in legs]
    fields = ("distance", "duration", "speed")
    with_nodes = all(item.get("nodes") for item in annotations)
    joined = {field: list(annotations[0][field]) for field in fields}
    if with_nodes:
        joined["nodes"] = list(annotations[0]["nodes"])
    for item in annotations[1:]:
        shared = 0
        if with_nodes:
            shared = next(
                (
                    size
                    for size in (2, 1)
                    if joined["nodes"][-size:] == item["nodes"][:size]
                ),
                0,
            )
            if not shared:
                # No common node: bridge the two chains with a zero-length segment.
                for field in fields:
                    joined[field].append(0.0)
        first = 0
        if shared == 2:
            distance = joined["distance"][-1] + item["distance"][0]
            duration = joined["duration"][-1] + item["duration"][0]
            joined["distance"][-1] = distance
            joined["duration"][-1] = duration
            if duration > 0:
                joined["speed"][-1] = round(distance / duration, 1)
            first = 1
        for field in fields:
            joined[field].extend(item[field][first:])
        if with_nodes:
            joined["nodes"].extend(item["nodes"][shared:])
    return joined


def _osrm_route(
    start: Place, end: Place, fetch: Fetch, via: Sequence[Place] = ()
) -> dict[str, Any]:
    coordinates = ";".join(
        f"{place.longitude},{place.latitude}" for place in (start, *via, end)
    )
    response = fetch(
        OSRM_URL + coordinates,
        {
            "overview": "full",
            "geometries": "geojson",
            "annotations": "distance,duration,speed,nodes",
        },
    )
    if response.get("code") != "Ok" or not response.get("routes"):
        raise ImportFailed(
            f"OSRM found no route: {response.get('message', response.get('code'))}"
        )
    return response


def _overpass_error_text(body: bytes) -> str:
    """The reason in an Overpass error page, or the start of an unexpected body."""
    text = body.decode("utf-8", "replace")
    match = search(r"Error</strong>:(.*?)</p>", text, DOTALL) or search(
        r"<title>(.*?)</title>", text, DOTALL
    )
    reason = " ".join((match.group(1) if match else text).split())
    return reason[:200] or "empty response"


def _overpass_failure(error: Exception) -> str:
    """A short reason for one server's failure."""
    if isinstance(error, HTTPError):
        try:
            body = error.read()
        except OSError:
            body = b""
        return f"HTTP {error.code}, {_overpass_error_text(body)}"
    if isinstance(error, URLError):
        return str(error.reason)
    return str(error) or type(error).__name__


def fetch_overpass(
    node_ids: Sequence[int], notify: Callable[[str], None] | None = None
) -> dict[str, Any]:
    """Fetch control nodes and the road ways touching the selected route.

    Each server in ``OVERPASS_SERVERS`` is tried in turn. When all fail, the
    error names every server and its reason.
    """
    ids = ",".join(map(str, node_ids))
    failures = []
    for url, timeout in OVERPASS_SERVERS:
        host = urlsplit(url).hostname
        if failures and notify is not None:
            notify(f"Retrying on the mirror {host}")
        query = (
            f"[out:json][timeout:{timeout}];"
            f"node(id:{ids})->.route_nodes;"
            'node.route_nodes[~"^(highway|crossing|stop)$"~"^(traffic_signals|stop|give_way|all)$"]'
            "->.controls;.controls out tags;"
            "(way(bn.route_nodes)[highway];way(bn.controls););out body;"
        )
        request = Request(
            url,
            data=urlencode({"data": query}).encode("utf-8"),
            headers={
                "User-Agent": USER_AGENT,
                "Content-Type": "application/x-www-form-urlencoded",
            },
            method="POST",
        )
        try:
            with urlopen(request, timeout=timeout + 10) as response:
                body = response.read()
            try:
                result = json.loads(body)
            except ValueError:
                raise ValueError(_overpass_error_text(body)) from None
            if not isinstance(result, dict) or not isinstance(
                result.get("elements"), list
            ):
                raise ValueError("unreadable response")
            if result.get("remark"):
                raise TimeoutError(result["remark"])
            return result
        except (OSError, ValueError) as error:
            failures.append(f"{host}: {_overpass_failure(error)}")
            # A rejected query fails on every server, so stop here.
            if (
                isinstance(error, HTTPError)
                and error.code not in OVERPASS_RETRY_STATUSES
            ):
                break
    raise ImportFailed("Overpass could not be reached. " + "; ".join(failures))


def route_events(
    annotation: dict[str, Any], overpass: dict[str, Any]
) -> list[dict[str, Any]]:
    """Project exact tagged OSRM route nodes and merge intersection signals."""
    node_ids = annotation.get("nodes") or []
    distances = np.r_[0.0, np.cumsum(annotation["distance"])]
    elements = overpass.get("elements", [])
    nodes = {
        element["id"]: element for element in elements if element["type"] == "node"
    }
    ways = [element for element in elements if element["type"] == "way"]
    parent_ways = {}
    for way in ways:
        for node_id in way.get("nodes", []):
            parent_ways.setdefault(node_id, []).append(way)
    positions = {}
    for index, node_id in enumerate(node_ids):
        positions.setdefault(node_id, []).append(index)

    def direction_matches(
        tags: dict[str, str], node_index: int, way: dict[str, Any]
    ) -> bool:
        tags_by_node = {**way.get("tags", {}), **tags}
        direction_tags = [
            tags_by_node.get("direction"),
            tags_by_node.get("traffic_signals:direction"),
            tags_by_node.get("stop:direction"),
        ]
        if not any(value in {"forward", "backward"} for value in direction_tags):
            return True
        way_nodes = way.get("nodes", [])
        way_positions = {node_id: index for index, node_id in enumerate(way_nodes)}
        for at in positions.get(node_ids[node_index], []):
            previous = next(
                (
                    way_positions[node_ids[i]]
                    for i in range(at - 1, -1, -1)
                    if node_ids[i] in way_positions
                ),
                None,
            )
            following = next(
                (
                    way_positions[node_ids[i]]
                    for i in range(at + 1, len(node_ids))
                    if node_ids[i] in way_positions
                ),
                None,
            )
            if previous is None or following is None or previous == following:
                continue
            forward = following > previous
            return all(
                value not in {"forward", "backward"} or (value == "forward") == forward
                for value in direction_tags
            )
        return True

    signals = []
    result = []
    for node_id, node in nodes.items():
        tags = node.get("tags", {})
        indexes = positions.get(node_id, [])
        if not indexes:
            continue
        index = indexes[0]
        node_ways = parent_ways.get(node_id, [])
        matching_ways = [
            way for way in node_ways if direction_matches(tags, index, way)
        ]
        if node_ways and not matching_ways:
            continue
        kind = None
        source = f"osm-node:{node_id}"
        if matching_ways:
            source += f";osm-way:{matching_ways[0]['id']}"
        # Points are stored to the centimetre, so a point and an event from the
        # same OSM node share one distance.
        event = {"distance_m": round(float(distances[index]), 2), "source": source}
        if tags.get("highway") == "traffic_signals":
            kind = "traffic_light"
        elif tags.get("crossing") == "traffic_signals":
            kind = "traffic_light"
            # A short, mostly green cycle is the estimate for a marked crossing.
            event.update(cycle_s=75.0, green_share=0.6)
        elif tags.get("highway") == "stop" or tags.get("stop") == "all":
            kind = "stop_sign"
            event["distance_m"] = round(max(0.0, event["distance_m"] - 3.0), 2)
            event["wait_s"] = 3.0
        elif tags.get("highway") == "give_way":
            kind = "give_way"
        if kind == "traffic_light":
            event["kind"] = kind
            signals.append(event)
        elif kind:
            event["kind"] = kind
            result.append(event)

    signal_groups = []
    for signal in sorted(signals, key=lambda event: event["distance_m"]):
        if (
            signal_groups
            and signal["distance_m"] - signal_groups[-1][-1]["distance_m"] <= 30
        ):
            signal_groups[-1].append(signal)
            continue
        signal_groups.append([signal])
    merged_signals = [group[0] for group in signal_groups]
    result.extend(merged_signals)

    result = [
        event for event in result if 20 <= event["distance_m"] <= distances[-1] - 20
    ]
    result.sort(key=lambda event: event["distance_m"])
    merged = []
    for event in result:
        if merged and event["distance_m"] - merged[-1]["distance_m"] < 5:
            if (
                event["kind"] == "traffic_light"
                and merged[-1]["kind"] != "traffic_light"
            ):
                merged[-1] = event
            continue
        merged.append(event)
    return merged


def _way_limit(tags: dict[str, str], direction: str) -> float | None:
    """Read a numeric limit applicable to the travel direction and vehicle."""
    keys = (
        f"maxspeed:motorcycle:{direction}",
        "maxspeed:motorcycle",
        f"maxspeed:{direction}",
        "maxspeed",
    )
    if any(f"{key}:conditional" in tags for key in keys):
        return None
    for key in keys:
        if key not in tags:
            continue
        match = fullmatch(r"\s*(\d+(?:\.\d+)?)\s*(km/h|kph|mph)?\s*", tags[key].lower())
        if not match:
            return None
        value = float(match[1]) * (0.44704 if match[2] == "mph" else 1 / 3.6)
        return value if 0 < value <= 500 else None
    return None


def mapped_speed_limits(
    annotation: dict[str, Any], overpass: dict[str, Any]
) -> list[dict[str, Any]]:
    """Match consecutive OSRM nodes to oriented edges of OSM ways."""
    nodes, lengths = annotation.get("nodes") or [], annotation["distance"]
    if len(nodes) != len(lengths) + 1:
        return [{"distance_m": 0.0}]
    pairs = list(zip(nodes, nodes[1:]))
    needed = set(pairs) | {(right, left) for left, right in pairs}
    limits = {}
    for way in overpass.get("elements", ()):
        tags = way.get("tags", {})
        if way["type"] != "way" or "highway" not in tags:
            continue
        line = way.get("nodes", ())
        one_way = tags.get(
            "oneway", "yes" if tags.get("junction") == "roundabout" else "no"
        )
        directions = []
        if one_way != "-1":
            directions.append((False, _way_limit(tags, "forward")))
        if one_way not in ("yes", "1", "true"):
            directions.append((True, _way_limit(tags, "backward")))
        for a, b in zip(line, line[1:]):
            for reverse, value in directions:
                pair = (b, a) if reverse else (a, b)
                if pair in needed:
                    limits.setdefault(pair, set()).add(value)

    def resolved(pair: tuple[int, int]) -> float | None:
        values = limits.get(pair)
        return next(iter(values)) if values and len(values) == 1 else None

    result, distance = [], 0.0
    for (a, b), length in zip(pairs, lengths, strict=True):
        if length <= 0:
            continue
        limit = resolved((a, b))
        if not result or result[-1]["max_speed_mps"] != limit:
            result.append({"distance_m": distance, "max_speed_mps": limit})
        distance += length
    # The accepted route length is stored to centimetre precision.
    return [point for point in result if point["distance_m"] < round(distance, 2)] or [
        {"distance_m": 0.0, "max_speed_mps": None}
    ]


def limit_targets(
    limits: list[dict[str, Any]], min_speed_fraction: float
) -> dict[float, dict[str, Any]]:
    """Maximum and minimum speed points from mapped limits.

    A known limit becomes a maximum point, and ``min_speed_fraction`` of it a
    minimum point. An unknown stretch gets no target: a point at its start
    switches the targets off after it, or, at the route start, the first known
    limit switches them off before it.
    """
    fields = (
        ("max_speed_mps", 1.0),
        *((("min_speed_mps", min_speed_fraction),) if min_speed_fraction > 0 else ()),
    )
    points, previous = {}, None
    for entry in limits:
        limit = entry["max_speed_mps"]
        values = {}
        if limit is not None:
            for field, share in fields:
                values[field] = round(limit * share, 4)
                if previous is None and entry["distance_m"] > 0:
                    values[field.removesuffix("_mps") + "_off"] = "before"
        elif previous is not None:
            for field, share in fields:
                values[field] = round(previous * share, 4)
                values[field.removesuffix("_mps") + "_off"] = "after"
        if values:
            points[float(entry["distance_m"])] = values
        previous = limit if limit is not None else previous
    return points


@lru_cache(maxsize=12)
def requested_path(
    start: Place, end: Place, via: tuple[Place, ...] = ()
) -> dict[str, Any]:
    return _osrm_route(start, end, fetch_json, via)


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


def stop_places(stops: Sequence[Stop]) -> tuple[Place, ...]:
    """The stops as plain places, which is all the router needs."""
    return tuple(Place(stop.latitude, stop.longitude) for stop in stops)


def preview_route(start: Place, end: Place, stops: Sequence[Stop] = ()) -> Track:
    route = requested_path(start, end, stop_places(stops))["routes"][0]
    path = [(lat, lon) for lon, lat in route["geometry"]["coordinates"]]
    return route_track(path, round(sum(join_legs(route["legs"])["distance"]), 2))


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
    report = progress or _ignore_progress
    raw = {
        "providers": ATTRIBUTION,
        "fetched_at": datetime.now(timezone.utc).isoformat(),
    }
    report("route")
    via = stop_places(stops)
    osrm = (
        requested_path(start, end, via)
        if fetch is fetch_json
        else _osrm_route(start, end, fetch, via)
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
        reply = _fetch_patiently(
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
        forecast = _fetch_patiently(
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
