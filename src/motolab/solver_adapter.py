"""Translate a route path problem to native solvers and normalize their replies."""

from dataclasses import dataclass, replace
from typing import Literal

import numpy as np
from ortools.linear_solver import pywraplp
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

MIP_TIME_LIMIT_MS = 15_000
MAX_MIP_TRANSITIONS = 350_000


@dataclass(frozen=True, slots=True)
class PathProblem:
    """Directed graph with additive costs, resource limits and optional time cost.

    Transition positions identify edges across the boundary. Nodes are integer
    indices in a layered acyclic graph, with one edge per node pair. The
    time cost is the maximum of the supplied affine terms, starting with zero.
    """

    source: int
    sink: int
    tails: np.ndarray
    heads: np.ndarray
    costs: np.ndarray
    time_s: np.ndarray
    fuel_kg: np.ndarray
    max_time_s: float
    max_fuel_kg: float
    time_penalty: tuple[np.ndarray, np.ndarray] | None = None


@dataclass(frozen=True, slots=True)
class PathSolution:
    method: str
    status: Literal["optimal", "feasible", "infeasible", "unknown"]
    path: np.ndarray | None = None
    objective: float | None = None
    best_bound: float | None = None
    detail: str | None = None


class _ShortestPath:
    """Solve the unit-flow model with SciPy's compiled shortest-path solver."""

    def __init__(self, problem):
        self.source = problem.source
        self.sink = problem.sink
        self.order = np.lexsort((problem.heads, problem.tails))
        heads = problem.heads[self.order].astype(np.int32)
        offsets = np.r_[
            0, np.cumsum(np.bincount(problem.tails, minlength=problem.sink + 1))
        ]
        self.matrix = csr_matrix(
            (problem.costs[self.order], heads, offsets),
            shape=(problem.sink + 1, problem.sink + 1),
        )

    def solve(self, costs):
        self.matrix.data = costs[self.order]
        distances, predecessors = dijkstra(
            self.matrix, indices=self.source, return_predecessors=True
        )
        if not np.isfinite(distances[self.sink]):
            return None
        selected = []
        node = self.sink
        while node != self.source:
            prior = predecessors[node]
            low, high = self.matrix.indptr[prior : prior + 2]
            local = self.matrix.indices[low:high].searchsorted(node)
            selected.append(self.order[low + local])
            node = prior
        return np.asarray(selected[::-1]), float(distances[self.sink])


def _fits_budget(problem, selected):
    return (
        problem.time_s[selected].sum() <= problem.max_time_s
        and problem.fuel_kg[selected].sum() <= problem.max_fuel_kg
    )


def _solve_time_goal(problem, shortest_path, selected, objective):
    """Bound the coupled problem with weighted shortest-path solves."""
    slopes, offsets = problem.time_penalty
    incumbent = None
    best = float("inf")
    bound = objective

    def consider(path, path_cost, elapsed):
        nonlocal incumbent, best
        total = path_cost + max(slopes * elapsed + offsets)
        if _fits_budget(problem, path) and total < best:
            incumbent, best = path, float(total)

    consider(selected, objective, problem.time_s[selected].sum())
    left, right = 1, len(slopes) - 1
    while left <= right:
        middle = (left + right) // 2
        path, weighted_cost = shortest_path.solve(
            problem.costs + slopes[middle] * problem.time_s
        )
        elapsed = problem.time_s[path].sum()
        active = int(np.argmax(slopes * elapsed + offsets))
        bound = max(bound, float(weighted_cost + offsets[middle]))
        consider(path, float(problem.costs[path].sum()), elapsed)
        if incumbent is not None and best - bound <= 1e-8 * max(1, abs(best)):
            break
        if active > middle:
            left = middle + 1
        else:
            right = middle - 1
    proved = incumbent is not None and best - bound <= 1e-8 * max(1, abs(best))
    return PathSolution(
        "SciPy shortest path",
        "optimal" if proved else "feasible" if incumbent is not None else "unknown",
        incumbent,
        best if incumbent is not None else None,
        min(bound, best),
    )


def _constrained_path(problem, initial):
    """Solve the same path model with coupled trip time and fuel constraints."""
    solver = pywraplp.Solver.CreateSolver("SCIP")
    if solver is None:
        raise RuntimeError("The OR-Tools package did not provide its SCIP backend.")
    solver.SetTimeLimit(MIP_TIME_LIMIT_MS)
    objective = solver.Objective()
    objective.SetMinimization()
    inf = solver.infinity()
    time = solver.RowConstraint(-inf, problem.max_time_s, "time_budget")
    fuel = solver.RowConstraint(-inf, problem.max_fuel_kg, "fuel_budget")
    goal_row = None
    if problem.time_penalty is not None:
        elapsed = solver.NumVar(0, problem.max_time_s, "elapsed")
        goal_row = solver.RowConstraint(0, 0, "elapsed_definition")
        goal_row.SetCoefficient(elapsed, -1)
        lateness = solver.NumVar(0, inf, "lateness_cost")
        objective.SetCoefficient(lateness, 1)
        # Convex piecewise-linear approximation of the squared lateness cost.
        # The first segment has zero cost for any elapsed time below the goal.
        slopes, offsets = problem.time_penalty
        for slope, offset in zip(slopes[1:], offsets[1:], strict=True):
            tangent = solver.RowConstraint(-inf, -offset, "")
            tangent.SetCoefficient(elapsed, slope)
            tangent.SetCoefficient(lateness, -1)
    balance = {}
    for node in np.unique(np.r_[problem.tails, problem.heads]):
        demand = int(node == problem.source) - int(node == problem.sink)
        balance[node] = solver.RowConstraint(demand, demand, "")
    variables = []
    for tail, head, edge_cost, seconds, mass in zip(
        problem.tails,
        problem.heads,
        problem.costs,
        problem.time_s,
        problem.fuel_kg,
        strict=True,
    ):
        variable = solver.BoolVar("")
        balance[tail].SetCoefficient(variable, 1)
        balance[head].SetCoefficient(variable, -1)
        time.SetCoefficient(variable, seconds)
        fuel.SetCoefficient(variable, mass)
        if goal_row is not None:
            goal_row.SetCoefficient(variable, seconds)
        objective.SetCoefficient(variable, edge_cost)
        variables.append(variable)
    active = set(map(int, initial))
    solver.SetHint(
        variables, [float(index in active) for index in range(len(variables))]
    )
    status = solver.Solve()
    if status == solver.INFEASIBLE:
        return PathSolution("SCIP", "infeasible")
    if status not in (solver.OPTIMAL, solver.FEASIBLE):
        return PathSolution("SCIP", "unknown")
    by_tail = {
        problem.tails[index]: index
        for index, var in enumerate(variables)
        if var.solution_value() > 0.5
    }
    selected = []
    node = problem.source
    while node != problem.sink:
        edge = by_tail.pop(node)
        selected.append(edge)
        node = problem.heads[edge]
    if by_tail:
        raise RuntimeError("SCIP returned disconnected route transitions.")
    return PathSolution(
        "SCIP",
        "optimal" if status == solver.OPTIMAL else "feasible",
        np.asarray(selected),
        objective.Value(),
        objective.BestBound(),
    )


def solve_path(problem: PathProblem) -> PathSolution:
    """Solve the neutral model, keeping proof status distinct from feasibility."""
    shortest_path = _ShortestPath(problem)
    shortest = shortest_path.solve(problem.costs)
    if shortest is None:
        return PathSolution("SciPy shortest path", "infeasible")
    path, cost = shortest
    if problem.time_penalty is not None:
        incumbent = _solve_time_goal(problem, shortest_path, path, cost)
    elif _fits_budget(problem, path):
        return PathSolution("SciPy shortest path", "optimal", path, cost, cost)
    else:
        incumbent = PathSolution("SciPy shortest path", "unknown")
    if incumbent.status == "optimal":
        return incumbent
    if incumbent.path is None:
        _, minimum_fuel = shortest_path.solve(problem.fuel_kg)
        _, minimum_time = shortest_path.solve(problem.time_s)
        if minimum_fuel > problem.max_fuel_kg or minimum_time > problem.max_time_s:
            return PathSolution("SciPy shortest path", "infeasible")
    if len(problem.tails) > MAX_MIP_TRANSITIONS:
        return replace(
            incumbent, detail="The coupled model exceeded the SCIP size limit."
        )
    result = _constrained_path(
        problem, path if incumbent.path is None else incumbent.path
    )
    if result.status == "unknown" and incumbent.path is not None:
        return replace(
            incumbent,
            detail="SCIP reached its time limit with a feasible plan from the weighted path solves.",
        )
    return result
