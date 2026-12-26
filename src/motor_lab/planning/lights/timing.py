"""The clock of every light a route meets, and which ones follow a wave."""

from bisect import bisect_left
from collections.abc import Sequence

import numpy as np

from ...road import RouteLookup
from ...route import Route, RouteEvent
from ...settings import Settings
from ...vehicles import Vehicle
from ..score import Score
from .cycle import Cycle
from .events import light_phases, signal_probability, signal_wait
from .policy import TimedSignal, choose_cycles
from .pricing import Signal


def time_lights(
    route: Route,
    lookup: RouteLookup,
    stations: list[float],
    signals: Sequence[RouteEvent],
    vehicle: Vehicle,
    settings: Settings,
    score: Score,
    idle_flow: np.ndarray,
) -> Sequence[TimedSignal]:
    """The lights of a plan. ``idle_flow`` is the fuel flow stopped, by interval."""
    if not signals:
        return ()
    heads: dict[str, RouteEvent] = {}
    for event in route.events:
        if event.wave:
            head = heads.setdefault(event.wave, event)
            if event.distance_m < head.distance_m:
                heads[event.wave] = event
    speeds = {wave.name: wave.speed_mps for wave in route.waves}
    start_stop = vehicle.start_stop
    previous: dict[str, tuple[int, float]] = {}
    timed = []
    for event in signals:
        station = bisect_left(stations, event.distance_m)
        reveal = max(0.0, event.distance_m - settings.event_visibility_m)
        # A wave runs on the clock of its first light.
        timing = heads.get(event.wave, event)
        limit = lookup.authored_band_at(np.nextafter(timing.distance_m, 0.0))[2]
        follows, lag_s = None, 0.0
        if event.wave:
            if event.wave in previous:
                follows, behind = previous[event.wave]
                lag_s = (stations[station] - behind) / speeds[event.wave]
            previous[event.wave] = (len(timed), stations[station])
        flow = float(idle_flow[station])
        timed.append(
            TimedSignal(
                Signal(
                    bisect_left(stations, reveal),
                    station,
                    signal_probability(timing, settings),
                    signal_wait(timing, settings),
                ),
                Cycle(
                    light_phases(timing, settings, limit),
                    settings.signal_bucket_s,
                    timing.countdown,
                ),
                flow,
                flow * start_stop.restart_fuel_idle_s,
                start_stop.minimum_stop_s if start_stop.enabled else float("inf"),
                score.time_weight / score.time_scale,
                score.fuel_weight / score.fuel_scale,
                follows=follows,
                lag_s=lag_s,
            )
        )
    return choose_cycles(timed, settings.signal_state_limit)
