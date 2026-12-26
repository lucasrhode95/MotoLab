"""The road path between places, with the usual speed of each road."""

from collections.abc import Sequence
from functools import lru_cache
from typing import Any

import numpy as np

from ..route import Track
from .geometry import route_track
from .places import Place, Stop, stop_places
from .web import Fetch, ImportFailed, fetch_json

OSRM_URL = "https://router.project-osrm.org/route/v1/driving/"
OSRM_LIMIT_SHARE = 0.8  # OSRM drives at this share of a mapped limit.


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


def osrm_route(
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


@lru_cache(maxsize=12)
def requested_path(
    start: Place, end: Place, via: tuple[Place, ...] = ()
) -> dict[str, Any]:
    return osrm_route(start, end, fetch_json, via)


def preview_route(start: Place, end: Place, stops: Sequence[Stop] = ()) -> Track:
    route = requested_path(start, end, stop_places(stops))["routes"][0]
    path = [(lat, lon) for lon, lat in route["geometry"]["coordinates"]]
    return route_track(path, round(sum(join_legs(route["legs"])["distance"]), 2))
