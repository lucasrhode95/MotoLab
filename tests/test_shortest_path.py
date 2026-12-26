"""The solvers behind a plan without lights."""

import numpy as np
import pytest

from motor_lab.planning.shortest_path import PathProblem, solve_path


@pytest.mark.parametrize(
    "budget, method, path",
    [
        (12, "Shortest path", [0, 2]),
        (6, "SCIP", [1, 3]),
        (3, "Shortest path", None),
    ],
)
def test_solver_adapter_returns_ordered_route_edges(budget, method, path):
    problem = PathProblem(
        source=0,
        sink=3,
        tails=np.array([0, 0, 1, 2]),
        heads=np.array([1, 2, 3, 3]),
        costs=np.array([1.0, 2.0, 1.0, 2.0]),
        time_s=np.array([5.0, 2.0, 5.0, 2.0]),
        fuel_kg=np.array([1.0, 1.0, 1.0, 1.0]),
        max_time_s=budget,
        max_fuel_kg=2,
    )
    solution = solve_path(problem)
    assert solution.method == method
    if path is None:
        assert solution.status == "infeasible" and solution.path is None
    else:
        assert solution.status == "optimal"
        assert solution.path.tolist() == path
        assert solution.objective == solution.best_bound == sum(problem.costs[path])


def test_solver_adapter_preserves_coupled_lateness_cost():
    problem = PathProblem(
        source=0,
        sink=4,
        tails=np.array([0, 0, 0, 1, 2, 3]),
        heads=np.array([1, 2, 3, 4, 4, 4]),
        costs=np.array([0.0, 3.5, 7.0, 0.0, 0.0, 0.0]),
        time_s=np.array([10.0, 7.0, 4.0, 0.0, 0.0, 0.0]),
        fuel_kg=np.zeros(6),
        max_time_s=12,
        max_fuel_kg=1,
        time_penalty=(np.array([0.0, 1.0, 3.0]), np.array([0.0, -5.0, -20.0])),
    )
    solution = solve_path(problem)
    assert solution.method == "SCIP" and solution.status == "optimal"
    assert solution.path.tolist() == [1, 4]
    assert solution.objective == solution.best_bound == 5.5
