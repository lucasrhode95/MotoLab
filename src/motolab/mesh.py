"""Distance mesh with exact route knots and bounded graph workload."""

from bisect import bisect_left, bisect_right, insort
from math import ceil, sqrt

STEP_LENGTHS = (0.5, 1, 1.5, 2, 3, 5, 8, 12, 18, 25, 37, 50, 75, 100, 150, 200, 250)
CHANGE_RADIUS_M = 120
MAX_INTERVALS = 20000
REFERENCE_SPEED_STEP = 0.5  # m/s; the default speed grid the cells were tuned for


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
    knots = [0.0, *route.knots]
    signal_stops = set(signal_distances)
    low, high = settings.step_min_m, settings.step_max_m
    # A coarser speed grid reaches its next speed in more distance, so the
    # launch cells grow with it; one launch jump must fit inside one cell.
    # Approach cells keep their size: braking and natural deceleration round
    # to the grid only once per glide, whatever the grid is.
    resolve = max(1.0, settings.speed_step_mps / REFERENCE_SPEED_STEP)
    lengths = sorted({low, high, *(step for step in STEP_LENGTHS if low < step < high)})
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
    # Keep stops and speed band boundaries exact. The environmental profile is
    # interpolated across any nearby control station we omit.
    protected = {
        0.0,
        route.length,
        *stops,
        *route.speed_knots,
        *route.condition_knots,
    }
    if stops:
        knots = [
            point
            for point in knots
            if point in protected
            or all(
                abs(stop - point) >= low
                for stop in stops[
                    bisect_left(stops, point - low) : bisect_right(stops, point + low)
                ]
            )
        ]
    launch_origins = ([0.0] if settings.start_speed_mps == 0 else []) + [
        distance for distance in stops if distance < route.length
    ]
    if resolve > 1:
        # A profile sample inside the first widened launch cell would split
        # it again, too short for one coarse speed jump from rest.
        knots = [
            point
            for point in knots
            if point in protected
            or not launch_origins
            or (before := bisect_left(launch_origins, point)) == 0
            or point - launch_origins[before - 1] >= 2 * resolve
        ]
    anchors = []
    for origin in launch_origins:
        offsets = (1, 8, 20) if origin in signal_stops else (1, 20, 50, 100)
        for offset in offsets:
            point = origin + offset
            index = bisect_left(knots, point)
            # Authored points already serve as anchors. Adding a station beside
            # one can leave too little room for even one speed grid increment.
            if (
                low <= offset
                and 0 < index < len(knots)
                and min(point - knots[index - 1], knots[index] - point) >= low
            ):
                anchors.append(point)
    # Enter the finer approach mesh before a coarse step can reach the line.
    # Signals retain a station at the default sighting distance regardless of
    # the selected visibility.
    base = sorted(set(knots) | set(anchors))
    for stop in stops:
        for offset in (100, 8 if stop in signal_stops else 20):
            point = stop - offset
            index = bisect_left(base, point)
            if (
                0 < index < len(base)
                and min(point - base[index - 1], base[index] - point) >= low
            ):
                insort(base, point)
    knots = base
    roads = [route.at((a + b) / 2) for a, b in zip(knots, knots[1:])]
    changes = [
        distance
        for distance, left, right in zip(knots[1:], roads, roads[1:])
        if (settings.use_speed_targets and left.band != right.band)
        or abs(left.grade_sin - right.grade_sin) >= 0.02
    ]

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
                elif remaining - step < low and remaining >= 2 * low:
                    result.append(x + remaining / 2)
                else:
                    result.append(min(end, round(x + step, 9)))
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
