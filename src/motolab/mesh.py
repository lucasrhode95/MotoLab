"""Distance mesh with exact route knots and bounded graph workload."""

from bisect import bisect_left, bisect_right
from math import ceil, sqrt

STEP_LENGTHS = (0.5, 1, 1.5, 2, 3, 5, 8, 12, 18, 25, 37, 50, 75, 100, 150, 200, 250)
CHANGE_RADIUS_M = 120
MAX_INTERVALS = 20000


def distance_mesh(
    route, settings, acceleration, braking, transition_limit, layer_work, scale
):
    knots = [0.0, *route.knots]
    roads = [route.at((a + b) / 2) for a, b in zip(knots, knots[1:])]
    changes = [
        distance
        for distance, left, right in zip(knots[1:], roads, roads[1:])
        if (settings.use_speed_targets and left.band != right.band)
        or abs(left.grade_sin - right.grade_sin) >= 0.02
    ]
    low, high = settings.step_min_m, settings.step_max_m
    lengths = sorted({low, high, *(step for step in STEP_LENGTHS if low < step < high)})
    if settings.start_speed_mps == 0:
        launch_anchors = [x for x in (1, 20, 50, 100) if low <= x < route.length]
        knots = sorted(set(knots) | set(launch_anchors))
        roads = [route.at((a + b) / 2) for a, b in zip(knots, knots[1:])]

    def stations(tau):
        result = [0.0]
        for end, road in zip(knots[1:], roads, strict=True):
            target = (
                max(1.0, road.band[1])
                if road.band and settings.use_speed_targets
                else 14.0
            )
            while result[-1] < end:
                if len(result) > MAX_INTERVALS:
                    return result
                x = result[-1]
                departing = sqrt(settings.start_speed_mps**2 + 2 * acceleration * x)
                arriving = (
                    sqrt(2 * braking * (route.length - x))
                    if settings.finish == "stop"
                    else target
                )
                expected = min(target, departing, arriving)
                cap = high
                if (settings.start_speed_mps == 0 and departing < 5) or (
                    settings.finish == "stop" and arriving < 5
                ):
                    cap = min(cap, max(low, 2))
                if settings.start_speed_mps == 0 and x < 100:
                    launch_cap = 2 if x < 20 else 5 if x < 50 else 12
                    cap = min(cap, max(low, launch_cap))
                change = bisect_left(changes, x - CHANGE_RADIUS_M)
                if change < len(changes) and changes[change] <= x + CHANGE_RADIUS_M:
                    cap = min(cap, max(low, 25))
                if expected == 0 or (settings.start_speed_mps == 0 and x < 1):
                    step = low
                else:
                    step = lengths[
                        bisect_right(lengths, max(low, min(cap, tau * expected))) - 1
                    ]
                # Absorb a very short remainder when that still respects the cap.
                remaining = end - x
                if remaining <= cap and remaining - step < low:
                    result.append(end)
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
