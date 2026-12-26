"""What a run assumes about each light and stop of a route."""

from ...route import Route, RouteEvent
from ...settings import Settings
from .cycle import amber_seconds


def signal_probability(event: RouteEvent, settings: Settings) -> float:
    if event.probability_closed is not None:
        return event.probability_closed
    return 1 - (event.green_share or settings.traffic_light_green_share)


def signal_wait(event: RouteEvent, settings: Settings) -> float:
    if event.wait_s is not None:
        return event.wait_s
    if event.cycle_s is not None:
        share = event.green_share or settings.traffic_light_green_share
        return event.cycle_s * (1 - share) / 2
    return settings.traffic_light_wait_s


def fixed_wait(event: RouteEvent, settings: Settings) -> float:
    """Seconds stopped at an event that always stops the vehicle."""
    if event.kind == "traffic_light":
        return signal_wait(event, settings)
    return settings.stop_sign_wait_s if event.wait_s is None else event.wait_s


def light_phases(
    event: RouteEvent, settings: Settings, limit_mps: float | None
) -> tuple[float, float, float]:
    """Green, amber and red seconds of a light's cycle."""
    cycle = event.cycle_s or settings.traffic_light_cycle_s
    share = event.green_share or settings.traffic_light_green_share
    amber = event.amber_s or amber_seconds(limit_mps)
    green = share * cycle
    red = cycle - green - amber
    if green < 5 or red < 5:
        raise ValueError(
            f"The light at {event.distance_m:g} m needs at least 5 s of green and "
            f"5 s of red; it has {green:.1f} s and {red:.1f} s"
        )
    return green, amber, red


def signal_events(route: Route) -> list[RouteEvent]:
    candidates = sorted(
        (event for event in route.events if event.is_uncertain),
        key=lambda event: event.distance_m,
    )
    signals = []
    for light in candidates:
        if not signals or light.distance_m - signals[-1].distance_m > 30:
            signals.append(light)
    kept = {id(light) for light in signals}
    for light in candidates:
        if id(light) not in kept and light.wave is not None:
            raise ValueError(
                f"The light at {light.distance_m:g} m in wave {light.wave} is "
                "within 30 m of another light; move it or take it out of the wave"
            )
    return signals
