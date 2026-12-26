"""Short ways to write the routes the tests drive."""

from typing import Any

from motor_lab.route import Route
from motor_lab.storage import read_route

# The flat route carries no speed targets; these tests use the 30/50/70 km/h band.
FLAT_BAND = {
    "distance_m": 0,
    "min_speed_mps": 30 / 3.6,
    "reference_speed_mps": 50 / 3.6,
    "max_speed_mps": 70 / 3.6,
}


def flat_route() -> Route:
    data = read_route("flat.json").model_dump(exclude_none=True)
    return Route.model_validate({**data, "points": [FLAT_BAND]})


def make_route(length_m: float, **fields: Any) -> Route:
    return Route.model_validate({"schema_version": 1, "length_m": length_m, **fields})


def light(distance_m: float, **fields: Any) -> dict[str, Any]:
    return {"distance_m": distance_m, "kind": "traffic_light", **fields}


def stop_sign(distance_m: float, **fields: Any) -> dict[str, Any]:
    return {"distance_m": distance_m, "kind": "stop_sign", **fields}
