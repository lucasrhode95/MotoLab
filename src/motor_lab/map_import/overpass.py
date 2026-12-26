"""Lights, signs and speed limits from OpenStreetMap."""

import json
from collections.abc import Callable, Sequence
from re import DOTALL, fullmatch, search
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import Request, urlopen

import numpy as np

from .web import USER_AGENT, ImportFailed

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
SPEED_SPACING_M = 400.0  # Shortest stretch with its own speed band.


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
