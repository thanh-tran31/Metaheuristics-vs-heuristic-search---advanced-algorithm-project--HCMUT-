"""Ant colony optimization with per-instance configuration."""
from collections import Counter
from dataclasses import dataclass, field
from math import sqrt
from random import Random
from time import perf_counter_ns

DIAG = sqrt(2)
MAX_COUNT = 1_000_000
MAX_ALPHA = 8
MAX_BETA = 128
MIN_DEPOSIT_PARAMETER = 1e-12
MAX_DEPOSIT_PARAMETER = 1_000_000


@dataclass
class ACOMetrics:
    """Work done by the most recent solve call, aggregated across ants."""

    solution_evaluations: int = 0
    node_expansions: int = 0
    candidate_evaluations: int = 0
    backtracks: int = 0
    best_cost_history: list[float | None] = field(default_factory=list)
    runtime_ms: float = 0.0


def validate_input(grid, start, goal):
    if not isinstance(grid, list) or not grid or not isinstance(grid[0], list) or not grid[0]:
        raise ValueError("grid must be a non-empty list of non-empty lists")
    width = len(grid[0])
    for row in grid:
        if not isinstance(row, list) or len(row) != width:
            raise ValueError("grid must be rectangular")
        if any(type(cell) is not int or cell not in (0, 1) for cell in row):
            raise ValueError("grid cells must be integers equal to 0 or 1")
    for name, point in (("start", start), ("goal", goal)):
        if not isinstance(point, tuple) or len(point) != 2 or any(type(c) is not int for c in point):
            raise ValueError(name + " must be an (x, y) tuple of two integers")
        x, y = point
        if not (0 <= x < width and 0 <= y < len(grid)) or grid[y][x] != 0:
            raise ValueError(name + " must be inside the grid on a free cell")


def octile(a, b):
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return max(dx, dy) + (DIAG - 1) * min(dx, dy)


def heuristic(v, goal):
    return 1.0 / (1.0 + octile(v, goal))


def neighbors(grid, u):
    x, y = u
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = x + dx, y + dy
            if not (0 <= ny < len(grid) and 0 <= nx < len(grid[0])):
                continue
            if grid[ny][nx] == 1:
                continue
            if dx != 0 and dy != 0:
                if grid[y][nx] == 1 or grid[ny][x] == 1:
                    continue
            yield (nx, ny)


def edge(a, b):
    return (a, b) if a < b else (b, a)


def path_cost(path):
    total = 0.0
    for a, b in zip(path, path[1:]):
        total += octile(a, b)
    return total


class ACOSolver:
    """Configurable ACO search on an 8-connected grid without corner-cutting.

    Each solve call starts with fresh pheromone and deterministic per-ant RNGs.
    Reusing an instance therefore produces the same path for the same input.
    """

    def __init__(self, *, seed=7, ants=12, rounds=15,
                 alpha=1, beta=32, rho=0.2, q=10.0, elite_weight=0):
        for name, value in (("ants", ants), ("rounds", rounds)):
            if type(value) is not int or not 0 <= value <= MAX_COUNT:
                raise ValueError(f"{name} must be an integer in [0, {MAX_COUNT}]")
        for name, value, maximum in (("alpha", alpha, MAX_ALPHA), ("beta", beta, MAX_BETA),
                                     ("rho", rho, 1)):
            if type(value) not in (int, float) or not 0 <= value <= maximum:
                raise ValueError(f"{name} must be a finite number in [0, {maximum}]")
        for name, value in (("q", q), ("elite_weight", elite_weight)):
            if type(value) not in (int, float) or (value != 0 and
                    not MIN_DEPOSIT_PARAMETER <= value <= MAX_DEPOSIT_PARAMETER):
                raise ValueError(f"{name} must be 0 or in [{MIN_DEPOSIT_PARAMETER}, {MAX_DEPOSIT_PARAMETER}]")
        self.seed = seed
        self.ants = ants
        self.rounds = rounds
        self.alpha = alpha
        self.beta = beta
        self.rho = rho
        self.q = q
        self.elite_weight = elite_weight
        self.metrics = ACOMetrics()

    def construct_ant(self, grid, start, goal, bonus, rng):
        """Build one ant's path; solve handles start == goal separately."""
        path = [start]
        seen = {start}
        metrics = self.metrics
        # Each reachable cell enters the stack at most once. Starting with one
        # cell gives at most V - 1 pushes and V pops for V reachable cells.
        while path:
            u = path[-1]
            metrics.node_expansions += 1
            options = [v for v in neighbors(grid, u) if v not in seen]
            if not options:
                metrics.backtracks += 1
                path.pop()
                continue
            metrics.candidate_evaluations += len(options)
            # Adjacent octile distances differ by at most sqrt(2), so the
            # common rescaling keeps eta between 1/3 and 3 even far from goal.
            current_h = 1.0 + octile(u, goal)
            weights = []
            for candidate in options:
                tau = 1.0 + bonus[edge(u, candidate)]
                eta = current_h * heuristic(candidate, goal)
                weights.append(tau ** self.alpha * eta ** self.beta)
            v = rng.choices(options, weights=weights, k=1)[0]
            path.append(v)
            seen.add(v)
            if v == goal:
                return path
        return None

    def evaporate_and_deposit(self, bonus, deposit):
        """Evaporate only the bonus, then add this round's deposits in place."""
        retention = 1.0 - self.rho
        for e in list(bonus):
            remaining = bonus[e] * retention
            if 1.0 + remaining == 1.0:
                del bonus[e]
            else:
                bonus[e] = remaining
        bonus.update(deposit)

    def solve(self, grid, start, goal):
        """Return a path or None and record the work done in self.metrics."""
        self.metrics = ACOMetrics()
        started = perf_counter_ns()
        try:
            validate_input(grid, start, goal)
            if start == goal:
                return [start]
            if self.ants == 0 or self.rounds == 0:
                return None
            return self.run_colony(grid, start, goal)
        finally:
            self.metrics.runtime_ms = (perf_counter_ns() - started) / 1e6

    def run_colony(self, grid, start, goal):
        """Update pheromone only after consuming all ants in a fixed order."""
        bonus = Counter()
        best = None
        best_cost = float("inf")
        for round_index in range(1, self.rounds + 1):
            deposit = Counter()
            for ant_index in range(1, self.ants + 1):
                rng = Random(f"{self.seed}:{round_index}:{ant_index}")
                path = self.construct_ant(grid, start, goal, bonus, rng)
                if path is None:
                    continue
                cost = path_cost(path)
                self.metrics.solution_evaluations += 1
                if self.alpha and self.q:
                    amount = self.q / cost
                    for a, b in zip(path, path[1:]):
                        deposit[edge(a, b)] += amount
                if cost < best_cost:
                    best = path
                    best_cost = cost
            if self.alpha and self.q:
                if best is not None and self.elite_weight:
                    amount = self.elite_weight * self.q / best_cost
                    for a, b in zip(best, best[1:]):
                        deposit[edge(a, b)] += amount
                self.evaporate_and_deposit(bonus, deposit)
            self.metrics.best_cost_history.append(best_cost if best is not None else None)
        return best


def solve(grid, start, goal):
    return ACOSolver().solve(grid, start, goal)
