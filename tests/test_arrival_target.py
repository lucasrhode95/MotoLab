"""Plans that must arrive by a given time, and how speed targets are tracked."""

import pytest
from routes import flat_route, light

from motor_lab.planning.solve import solve
from motor_lab.planning.trace import Tracking
from motor_lab.route import Route
from motor_lab.settings import Settings
from motor_lab.storage import read_route


@pytest.fixture(scope="module")
def hills_plans(bike):
    """Solve the built-in hills route once per objective and arrival target."""
    route = read_route("hills.json")
    plans = {}

    def plan(objective, target_s=None):
        if (objective, target_s) not in plans:
            plans[objective, target_s] = solve(
                route.model_copy(update={"time_goal_s": target_s}),
                bike,
                Settings(objective=objective, use_speed_targets=False),
            )
        return plans[objective, target_s]

    return plan


def test_penalty_duration_and_independent_time_goal(bike):
    tracking = Tracking()
    tracking.add((5, 10, 20), 0, 10, 2)
    assert tracking.below_s == 1
    assert tracking.max_below_mps == 5
    assert tracking.below_integral == pytest.approx(0.25 / 3)
    tracking.add((5, 10, 20), 25, 25, 3)
    assert tracking.above_s == 3
    assert tracking.above_integral == pytest.approx(0.75)
    for speed in (9, 11):
        deviation = Tracking()
        deviation.add((5, 10, 20), speed, speed, 5)
        assert deviation.tracking_integral == pytest.approx(0.05)
    route = flat_route()
    route.time_goal_s = 30
    targeted = solve(route, bike, Settings(objective="economy", finish="rolling"))
    disabled = solve(
        route,
        bike,
        Settings(objective="economy", use_speed_targets=False),
    )
    assert targeted["feasible"] and disabled["feasible"]
    assert targeted["goal"]["difference_s"] > 0
    assert targeted["speed_tracking"]["below_s"] > 0
    assert targeted["summary"]["finish_speed_mps"] >= 30 / 3.6
    assert disabled["goal"]["target_s"] == 30
    assert "speed_tracking" not in disabled


def test_objective_tradeoff_without_speed_targets(hills_plans):
    economy, balanced, performance = (
        hills_plans(name)["summary"] for name in ("economy", "balanced", "performance")
    )
    assert economy["fuel_l"] <= balanced["fuel_l"] <= performance["fuel_l"]
    assert (
        performance["travel_time_s"]
        <= balanced["travel_time_s"]
        <= economy["travel_time_s"]
    )


def test_arrival_target_speeds_up_balanced_and_performance(hills_plans):
    free = hills_plans("balanced")
    assert "goal" not in free
    free_s = free["summary"]["travel_time_s"]
    tight = hills_plans("balanced", 0.8 * free_s)
    assert tight["goal"]["target_s"] == pytest.approx(0.8 * free_s)
    assert tight["summary"]["travel_time_s"] < 0.95 * free_s
    assert tight["summary"]["fuel_l"] > free["summary"]["fuel_l"]
    # A target the plan already meets changes nothing.
    assert hills_plans("balanced", 1.5 * free_s)["summary"][
        "travel_time_s"
    ] == pytest.approx(free_s, rel=1e-6)
    # Performance already pays for every second; lateness is extra on top.
    fast = hills_plans("performance")["summary"]["travel_time_s"]
    pushed = hills_plans("performance", 1)["summary"]["travel_time_s"]
    assert pushed < fast


def test_unreachable_arrival_target_stays_feasible_and_arrives_early(hills_plans):
    free = hills_plans("performance")["summary"]["travel_time_s"]
    times = []
    for objective in ("economy", "balanced", "performance"):
        result = hills_plans(objective, 1)
        assert result["feasible"], result.get("reason")
        assert result["goal"]["difference_s"] > 0
        times.append(result["summary"]["travel_time_s"])
    assert max(times) < free
    assert max(times) < 1.01 * min(times)


def test_arrival_target_prices_expected_time_with_signals(bike):
    route = {
        "schema_version": 1,
        "length_m": 500,
        "events": [light(250, mode="probabilistic", probability_closed=0.5, wait_s=10)],
    }
    settings = Settings(
        objective="balanced",
        use_speed_targets=False,
        finish="rolling",
        event_visibility_m=500,
    )
    free = solve(Route.model_validate(route), bike, settings)
    tight = solve(Route.model_validate({**route, "time_goal_s": 5}), bike, settings)
    assert free["feasible"] and tight["feasible"], tight.get("reason")
    assert "goal" not in free["expected"]
    goal = tight["expected"]["goal"]
    assert goal["target_s"] == 5
    assert goal["difference_s"] == pytest.approx(tight["expected"]["travel_time_s"] - 5)
    assert tight["expected"]["travel_time_s"] < 0.9 * free["expected"]["travel_time_s"]
