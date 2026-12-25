"""Pheromone inheritance across serial planning calls within one episode."""
from collections import Counter
from random import Random
from time import perf_counter_ns

from .solver import ACOMetrics, ACOSolver, edge, neighbors, path_cost, validate_input


class AdaptiveACOSolver(ACOSolver):
    def __init__(self, *, goal_retention=0.5, **parameters):
        super().__init__(**parameters)
        if not 0 <= goal_retention <= 1:
            raise ValueError("goal_retention must be in [0, 1]")
        self.goal_retention = goal_retention
        self.reset()

    def reset(self):
        self.bonus = Counter()
        self.previous_goal = None
        self.shape = None
        self.retained = self.invalidated = self.forgotten = 0

    def _prepare(self, grid, goal):
        shape = len(grid), len(grid[0])
        self.invalidated = self.forgotten = 0
        factor = self.goal_retention if self.previous_goal != goal else 1
        for a, b in list(self.bonus):
            if self.shape != shape or grid[a[1]][a[0]] or b not in neighbors(grid, a):
                del self.bonus[a,b]
                self.invalidated += 1
            elif factor == 0:
                del self.bonus[a,b]
                self.forgotten += 1
            else:
                self.bonus[a,b] *= factor
        self.retained = len(self.bonus)
        self.shape, self.previous_goal = shape, goal

    def solve(self, grid, start, goal):
        """Return a path or None and record the work done in self.metrics."""
        self.metrics = ACOMetrics()
        started = perf_counter_ns()
        try:
            validate_input(grid, start, goal)
            self._prepare(grid, goal)
            if start == goal:
                return [start]
            if self.ants == 0 or self.rounds == 0:
                return None
            return self.run_colony(grid, start, goal)
        finally:
            self.metrics.runtime_ms = (perf_counter_ns() - started) / 1e6

    def run_colony(self, grid, start, goal):
        """Update pheromone only after consuming all ants in a fixed order."""
        bonus = self.bonus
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
