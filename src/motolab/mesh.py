"""Distance mesh on one checkpoint grid, with bounded graph workload."""

from bisect import bisect_left, bisect_right
from math import ceil, floor, sqrt

STEP_LENGTHS = (0.5, 1, 1.5, 2, 3, 5, 8, 12, 18, 25, 37, 50, 75, 100, 150, 200, 250)
CHANGE_RADIUS_M = 120
MAX_INTERVALS = 20000
REFERENCE_SPEED_STEP = 0.5  # m/s; the default speed grid the cells were tuned for


def grid_point(distance, step, length):
    """The grid point nearest to a distance.

    The grid is every multiple of the step that leaves at least one step
    before the route end, plus the route end itself. Ties go to the farther
    point.
    """
    last = (
        round(floor((length - step) / step + 1e-9) * step, 9) if length >= step else 0.0
    )
    candidate = round(max(0, floor(distance / step + 0.5)) * step, 9)
    if candidate <= last:
        return candidate
    return length if length - distance <= distance - last else last


def grid_route(route, step):
    """The route with every event moved to its nearest grid point."""
    snap = [
        grid_point(event.distance_m, step, route.length_m) for event in route.events
    ]
    seen = {}
    for event, distance in zip(route.events, snap):
        if distance in seen:
            raise ValueError(
                f"The minimum distance step of {step:g} m puts the events at "
                f"{seen[distance]:g} m and {event.distance_m:g} m on the same "
                "checkpoint. Lower the minimum distance step."
            )
        seen[distance] = event.distance_m
    for event, distance in zip(route.events, snap):
        stopping = event.kind == "stop_sign" or (
            event.kind == "traffic_light" and (event.mode or "probabilistic") != "open"
        )
        if stopping and distance in (0.0, route.length_m):
            where = "start" if distance == 0.0 else "end"
            raise ValueError(
                f"The minimum distance step of {step:g} m moves the "
                f"{event.kind.replace('_', ' ')} at {event.distance_m:g} m onto "
                f"the route {where}. Lower the minimum distance step."
            )
    events = [
        event.model_copy(update={"distance_m": distance})
        for event, distance in zip(route.events, snap)
    ]
    return route.model_copy(update={"events": events})


def distance_mesh(
    route,
    settings,
    acceleration,
    braking,
    transition_limit,
    layer_work,
    scale,
    signal_distances=(),
):
    q = low = settings.step_min_m
    high = settings.step_max_m
    signal_stops = set(signal_distances)
    # A coarser speed grid reaches its next speed in more distance, so the
    # launch cells grow with it; one launch jump must fit inside one cell.
    # Approach cells keep their size: braking and natural deceleration round
    # to the grid only once per glide, whatever the grid is.
    resolve = max(1.0, settings.speed_step_mps / REFERENCE_SPEED_STEP)
    lengths = sorted(
        {
            round(q * floor(step / q + 1e-9), 9)
            for step in (low, high, *STEP_LENGTHS)
            if low <= step <= high
        }
    )
    stops = sorted(
        {
            event.distance_m
            for event in route.events
            if event.kind == "stop_sign"
            or event.kind == "traffic_light"
            and event.mode == "closed"
        }
        | ({route.length} if settings.finish == "stop" else set())
        | signal_stops
    )
    knots = {
        0.0,
        route.length,
        *stops,
        *(
            event.distance_m
            for event in route.events
            if event.kind == "stop_sign"
            or event.kind == "traffic_light"
            and (event.mode or "probabilistic") != "open"
        ),
        *(
            grid_point(x, q, route.length)
            for x in route.speed_knots | route.condition_knots
            if 0 < x < route.length
        ),
    }
    launch_origins = ([0.0] if settings.start_speed_mps == 0 else []) + [
        distance for distance in stops if distance < route.length
    ]
    anchors = []
    for origin in launch_origins:
        offsets = (1, 8, 20) if origin in signal_stops else (1, 20, 50, 100)
        for offset in offsets:
            point = grid_point(origin + offset, q, route.length)
            if low <= offset and 0 < point < route.length:
                anchors.append(point)
    # Enter the finer approach mesh before a coarse step can reach the line.
    # Signals retain a station at the default sighting distance regardless of
    # the selected visibility.
    base = set(knots) | set(anchors)
    for stop in stops:
        for offset in (100, 8 if stop in signal_stops else 20):
            point = grid_point(stop - offset, q, route.length)
            if 0 < point < route.length:
                base.add(point)
    knots = sorted(base)
    roads = [route.at((a + b) / 2) for a, b in zip(knots, knots[1:])]
    changes = set()
    elevation = route.series["elevation_m"]
    for index in range(1, len(elevation.x) - 1):
        x = elevation.x[index]
        if not 0 < x < route.length:
            continue
        before = (elevation.y[index] - elevation.y[index - 1]) / (
            x - elevation.x[index - 1]
        )
        after = (elevation.y[index + 1] - elevation.y[index]) / (
            elevation.x[index + 1] - x
        )
        if abs(after - before) >= 0.02:
            changes.add(grid_point(x, q, route.length))
    if settings.use_speed_targets:
        for x in route.speed_knots:
            if 0 < x < route.length and route.band_at(
                max(0.0, x - 1e-6)
            ) != route.band_at(x):
                changes.add(grid_point(x, q, route.length))
    changes = sorted(changes)

    def stations(tau):
        result = [0.0]
        for end, road in zip(knots[1:], roads, strict=True):
            target = (
                max(1.0, road.band[1])
                if road.band and road.band[1] is not None and settings.use_speed_targets
                else 14.0
            )
            while result[-1] < end:
                if len(result) > MAX_INTERVALS:
                    return result
                x = result[-1]
                prior_index = bisect_right(stops, x) - 1
                origin = stops[prior_index] if prior_index >= 0 else None
                if origin is not None:
                    departing = sqrt(2 * acceleration * (x - origin))
                else:
                    departing = sqrt(settings.start_speed_mps**2 + 2 * acceleration * x)
                next_index = bisect_right(stops, x)
                arrival = stops[next_index] if next_index < len(stops) else None
                arriving = (
                    sqrt(2 * braking * (arrival - x)) if arrival is not None else target
                )
                expected = min(target, departing, arriving)
                cap = high
                if (origin is not None or settings.start_speed_mps == 0) and (
                    departing < 5
                ):
                    cap = min(cap, max(low, 2 * resolve))
                if arriving < 5:
                    cap = min(cap, max(low, 2))
                if arrival is not None:
                    distance_to_stop = arrival - x
                    if arrival in signal_stops:
                        if distance_to_stop < 8:
                            cap = min(cap, max(low, 2))
                    elif distance_to_stop < 20:
                        cap = min(cap, max(low, 2))
                    elif distance_to_stop < 100:
                        cap = min(cap, max(low, 5))
                if (
                    origin is not None
                    and x - origin < 100
                    or origin is None
                    and settings.start_speed_mps == 0
                    and x < 100
                ):
                    launch_distance = x - origin if origin is not None else x
                    if origin in signal_stops:
                        launch_cap = (
                            2 * resolve
                            if launch_distance < 8
                            else 5 * resolve
                            if launch_distance < 20
                            else 12 * resolve
                            if launch_distance < 40
                            else high
                        )
                    else:
                        launch_cap = (
                            2 * resolve
                            if launch_distance < 20
                            else 5 * resolve
                            if launch_distance < 50
                            else 12 * resolve
                        )
                    cap = min(cap, max(low, launch_cap))
                change = bisect_left(changes, x - CHANGE_RADIUS_M)
                if change < len(changes) and changes[change] <= x + CHANGE_RADIUS_M:
                    cap = min(cap, max(low, 25))
                if expected == 0 or (
                    origin is None and settings.start_speed_mps == 0 and x < 1
                ):
                    step = low
                else:
                    step = lengths[
                        bisect_right(lengths, max(low, min(cap, tau * expected))) - 1
                    ]
                # Absorb a very short remainder when that still respects the cap.
                remaining = end - x
                if remaining <= step + 1e-8 or (
                    remaining <= cap and remaining - step < low
                ):
                    result.append(end)
                    continue
                if remaining - step < low and remaining >= 2 * low:
                    point = round(x + q * floor(remaining / (2 * q) + 1e-9), 9)
                else:
                    point = min(end, round(x + step, 9))
                # No interval but the last may be shorter than the step.
                if end - point < low - 1e-9:
                    result.append(end)
                else:
                    result.append(point)
        return result

    coarsest = stations(2 * high)
    minimum_budget = len(coarsest) - 1
    if coarsest[-1] != route.length:
        raise ValueError(
            "The route requires too many control intervals. Increase the maximum step or shorten the route."
        )
    desired = (
        int(settings.interval_budget * scale)
        if settings.interval_budget is not None
        else None
    )
    if desired is None:
        desired = min(
            ceil(route.length / 25) + 18, int(transition_limit / layer_work * scale)
        )
        # Keep the cruise-grid budget comparable when the first metre is split.
        if low == 0.5 and settings.start_speed_mps == 0:
            desired += 1
    budget = max(desired, minimum_budget)
    lower, upper = 0.0, 2 * high
    result = coarsest
    for _ in range(16):
        tau = (lower + upper) / 2
        candidate = stations(tau)
        if candidate[-1] != route.length or len(candidate) - 1 > budget:
            lower = tau
        else:
            upper, result = tau, candidate
    return result, budget, minimum_budget
