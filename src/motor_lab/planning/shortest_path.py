"""Translate a route path problem to native solvers and normalize their replies."""

from dataclasses import dataclass, replace
from typing import Literal

import numpy as np
from ortools.linear_solver import pywraplp
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from ..progress import ProgressCallback, StageProgress

MIP_TIME_LIMIT_MS = 15_000
MAX_MIP_TRANSITIONS = 60_000
# Fixed upper bound on the time and fuel pricing passes, so the bar can close.
PRICE_PASSES = 128


@dataclass(frozen=True, slots=True)
class PathProblem:
    """Directed graph with additive costs, resource limits and optional time cost.

    Transition positions identify edges across the boundary. Nodes are integer
    indices in an acyclic graph, with at most one edge per node pair. The
    time cost is the maximum of the supplied affine terms, starting with zero.
    Optional ``stages`` give each edge's position along the route, increasing
    along every path, so the search can price time differently by position.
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
    stages: np.ndarray | None = None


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

    def __init__(self, problem: PathProblem):
        # Number only the nodes in use: most of a layered graph is unreachable.
        used = np.zeros(problem.sink + 1, dtype=bool)
        used[problem.tails] = used[problem.heads] = True
        compact = np.cumsum(used, dtype=np.int32) - 1
        tails, heads = compact[problem.tails], compact[problem.heads]
        self.source, self.sink = compact[[problem.source, problem.sink]]
        self.order = np.lexsort((heads, tails))
        count = int(used.sum())
        offsets = np.r_[0, np.cumsum(np.bincount(tails, minlength=count))]
        self.matrix = csr_matrix(
            (problem.costs[self.order], heads[self.order], offsets),
            shape=(count, count),
        )

    def solve(self, costs: np.ndarray) -> tuple[np.ndarray, float] | None:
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


def _fits_budget(problem: PathProblem, selected: np.ndarray) -> bool:
    return (
        problem.time_s[selected].sum() <= problem.max_time_s
        and problem.fuel_kg[selected].sum() <= problem.max_fuel_kg
    )


def _solve_time_goal(
    problem: PathProblem,
    shortest_path: _ShortestPath,
    selected: np.ndarray,
    objective: float,
) -> PathSolution:
    """Bound the coupled problem with weighted shortest-path solves."""
    slopes, offsets = problem.time_penalty
    incumbent = None
    best = float("inf")
    bound = objective

    def consider(path: np.ndarray, path_cost: float, elapsed: float) -> None:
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


POOL_LABELS = 96


def _pool_path(
    problem: PathProblem, paths: list[np.ndarray]
) -> tuple[np.ndarray, float] | None:
    """Exact time-constrained search restricted to the union of candidate paths.

    Labels carry elapsed time, cost and fuel. Nodes are settled in topological
    order; dominated labels are dropped and each node keeps at most
    ``POOL_LABELS`` labels spread across time.
    """
    edges = np.unique(np.concatenate(paths))
    outgoing, indegree = {}, {}
    for edge in edges:
        tail, head = int(problem.tails[edge]), int(problem.heads[edge])
        outgoing.setdefault(tail, []).append(edge)
        indegree[head] = indegree.get(head, 0) + 1
        indegree.setdefault(tail, 0)
    order, ready = [], [node for node, count in indegree.items() if count == 0]
    while ready:
        node = ready.pop()
        order.append(node)
        for edge in outgoing.get(node, ()):
            head = int(problem.heads[edge])
            indegree[head] -= 1
            if not indegree[head]:
                ready.append(head)
    remaining = {int(problem.sink): 0.0}
    for node in reversed(order):
        for edge in outgoing.get(node, ()):
            head = int(problem.heads[edge])
            if head in remaining:
                value = remaining[head] + problem.time_s[edge]
                remaining[node] = min(remaining.get(node, np.inf), value)
    labels = {int(problem.source): [(0.0, 0.0, 0.0, None, None)]}
    for node in order:
        candidates = sorted(labels.get(node, ()), key=lambda item: item[:2])
        front, cheapest = [], np.inf
        for label in candidates:
            if label[1] < cheapest - 1e-12:
                front.append(label)
                cheapest = label[1]
        if len(front) > POOL_LABELS:
            keep = np.unique(np.linspace(0, len(front) - 1, POOL_LABELS).round())
            front = [front[int(i)] for i in keep]
        labels[node] = front
        for edge in outgoing.get(node, ()):
            head = int(problem.heads[edge])
            for label in front:
                elapsed = label[0] + problem.time_s[edge]
                fuel = label[2] + problem.fuel_kg[edge]
                if (
                    elapsed + remaining.get(head, np.inf) <= problem.max_time_s
                    and fuel <= problem.max_fuel_kg
                ):
                    labels.setdefault(head, []).append(
                        (elapsed, label[1] + problem.costs[edge], fuel, label, edge)
                    )
    final = labels.get(int(problem.sink))
    if not final:
        return None
    label = min(final, key=lambda item: item[1])
    cost, selected = label[1], []
    while label[3] is not None:
        selected.append(label[4])
        label = label[3]
    return np.asarray(selected[::-1]), float(cost)


def _price_time(
    problem: PathProblem,
    shortest_path: _ShortestPath,
    selected: np.ndarray,
    objective: float,
    progress: ProgressCallback | None = None,
) -> PathSolution:
    """Price travel time until shortest paths bracket the time budget.

    For any price λ ≥ 0, the priced shortest-path cost minus λ times the
    budget is a lower bound on the constrained optimum (Lagrangian duality).
    The paths found while bracketing then seed an exact search on their union.
    """
    budget = problem.max_time_s
    fast = shortest_path.solve(problem.time_s)
    if fast is None or fast[1] > budget:
        return PathSolution("SciPy shortest path", "infeasible")
    stage = StageProgress(progress, "pricing", PRICE_PASSES)
    passes = 0

    def tick() -> None:
        nonlocal passes
        passes += 1
        stage.advance(passes)

    incumbent, best, bound = None, float("inf"), -float("inf")
    pool = [selected, fast[0]]

    def evaluate(price: float) -> float:
        nonlocal incumbent, best, bound
        tick()
        path, priced = shortest_path.solve(problem.costs + price * problem.time_s)
        pool.append(path)
        bound = max(bound, priced - price * budget)
        cost = float(problem.costs[path].sum())
        if _fits_budget(problem, path) and cost < best:
            incumbent, best = path, cost
        return problem.time_s[path].sum()

    def converged() -> bool:
        return incumbent is not None and best - bound <= 1e-6 * max(1, abs(best))

    low, high = 0.0, max(1e-6, objective / max(budget, 1e-9))
    while evaluate(high) > budget and high < 1e12:
        low, high = high, high * 4
    for _ in range(30):
        if converged() or high - low <= 1e-9 * max(1, high):
            break
        middle = (low + high) / 2
        if evaluate(middle) > budget:
            low = middle
        else:
            high = middle
    if not converged() and problem.stages is not None:
        # Near the breakpoint, plans jump from too slow to faster than needed.
        # Pricing the leading stages lower and the rest higher blends a slower
        # and a faster plan along the route; each solve is exact for its pricing.
        top = int(problem.stages.max()) + 1
        for spread in (1.5, 4.0):
            first, second = low / spread, high * spread
            feasible, infeasible = 0, top
            while infeasible - feasible > 1:
                tick()
                split = (feasible + infeasible) // 2
                price = np.where(problem.stages < split, first, second)
                path, _ = shortest_path.solve(problem.costs + price * problem.time_s)
                pool.append(path)
                cost = float(problem.costs[path].sum())
                if _fits_budget(problem, path):
                    feasible = split
                    if cost < best:
                        incumbent, best = path, cost
                else:
                    infeasible = split
    if not converged():
        for price in np.geomspace(max(low, high / 8), high * 8, 12):
            evaluate(price)
        pooled = _pool_path(problem, pool)
        if pooled is not None and pooled[1] < best:
            incumbent, best = pooled
    stage.finish()
    proved = converged()
    return PathSolution(
        "SciPy shortest path",
        "optimal" if proved else "feasible" if incumbent is not None else "unknown",
        incumbent,
        best if incumbent is not None else None,
        min(bound, best),
    )


def _constrained_path(problem: PathProblem, initial: np.ndarray) -> PathSolution:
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


def solve_path(
    problem: PathProblem, progress: ProgressCallback | None = None, exact=True
) -> PathSolution:
    """Solve the neutral model, keeping proof status distinct from feasibility.

    Without ``exact``, the best plan of the shortest-path solves is enough.
    """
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
        incumbent = _price_time(problem, shortest_path, path, cost, progress)
        if incumbent.status == "infeasible":
            return incumbent
    if incumbent.status == "optimal":
        return incumbent
    if incumbent.path is None:
        _, minimum_fuel = shortest_path.solve(problem.fuel_kg)
        _, minimum_time = shortest_path.solve(problem.time_s)
        if minimum_fuel > problem.max_fuel_kg or minimum_time > problem.max_time_s:
            return PathSolution("SciPy shortest path", "infeasible")
    if not exact:
        return incumbent
    if len(problem.tails) > MAX_MIP_TRANSITIONS:
        return replace(
            incumbent, detail="The coupled model exceeded the SCIP size limit."
        )
    result = _constrained_path(
        problem, path if incumbent.path is None else incumbent.path
    )
    if incumbent.path is None or (
        result.path is not None and result.objective <= incumbent.objective
    ):
        if result.best_bound is not None and incumbent.best_bound is not None:
            result = replace(
                result, best_bound=max(result.best_bound, incumbent.best_bound)
            )
        return result
    bounds = [b for b in (result.best_bound, incumbent.best_bound) if b is not None]
    return replace(
        incumbent,
        best_bound=min(max(bounds), incumbent.objective),
        detail="SCIP did not improve the plan from the weighted path solves.",
    )
