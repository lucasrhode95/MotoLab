"""Addresses, pasted coordinates and stops."""

from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
from re import IGNORECASE, fullmatch
from typing import Any

from .web import ImportFailed, fetch_json

GEOCODER_URL = "https://photon.komoot.io/api/"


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


def stop_places(stops: Sequence[Stop]) -> tuple[Place, ...]:
    """The stops as plain places, which is all the router needs."""
    return tuple(Place(stop.latitude, stop.longitude) for stop in stops)
