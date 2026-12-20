"""Hybrid ACO-A* solver guiding ant colonies with an obstacle-aware A* heuristic matrix.

Extends `src.aco.solver.ACOSolver` directly while replacing wall-blind Octile
distances with `src.astar.heuristics.compute_heuristic_matrix(grid, goal, mode="exact")`
(computed via Reverse Dijkstra on the 1-based BinaryMinHeap).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from time import perf_counter_ns

from src.aco.solver import (
    ACOMetrics,
    ACOSolver,
    edge,
    neighbors,
    octile,
    validate_input,
)
from src.astar.heuristics import compute_heuristic_matrix

GUIDANCE_MODES: tuple[str, ...] = ("exact", "octile")


@dataclass
class HybridACOMetrics(ACOMetrics):
    """ACO metrics extended with A* heuristic-matrix precomputation overhead."""

    precompute_ms: float = 0.0
    guidance_mode: str = "exact"


class HybridACOAStarSolver(ACOSolver):
    """Ant Colony Optimization guided by an A* heuristic distance matrix `H[y][x]`.

    At each step from cell `u` to candidate neighbor `v`:
      - Let `H[u]` and `H[v]` be the obstacle-aware distances to `goal` from
        `compute_heuristic_matrix(grid, goal, mode=guidance)`.
      - Let `detour(u, v) = max(0, c(u, v) + H[v] - H[u])` be the Bellman/A*
        step-excess cost (`0` along optimal edges, `> 0` into dead-ends/detours).
      - The rescaled heuristic desirability is:
            eta(u -> v) = (1 + H[u]) / (1 + H[v] + detour(u, v))
        which stays strictly within `[0.19, 2.42]` for all grid sizes (overflow-safe
        for all `beta in [0, 128]`), coincides with `ACOSolver`'s rescaled ratio on
        optimal steps, and penalizes wall-trapped detours while preserving stochastic
        exploration and pheromone learning `tau^alpha * eta^beta`.
    """

    def __init__(
        self,
        *,
        seed: int = 7,
        ants: int = 12,
        rounds: int = 15,
        alpha: float = 1,
        beta: float = 32,
        rho: float = 0.2,
        q: float = 10.0,
        elite_weight: float = 0,
        guidance: str = "exact",
    ) -> None:
        super().__init__(
            seed=seed,
            ants=ants,
            rounds=rounds,
            alpha=alpha,
            beta=beta,
            rho=rho,
            q=q,
            elite_weight=elite_weight,
        )
        if guidance not in GUIDANCE_MODES:
            raise ValueError(f"guidance must be one of {GUIDANCE_MODES}, got {guidance!r}")
        self.guidance: str = guidance
        self.metrics: HybridACOMetrics = HybridACOMetrics(guidance_mode=guidance)
        self._h_matrix: list[list[float]] = []

    def construct_ant(self, grid, start, goal, bonus, rng):
        """Construct one ant's path using obstacle-aware heuristic matrix guidance."""
        path = [start]
        seen = {start}
        metrics = self.metrics
        h_mat = self._h_matrix

        while path:
            u = path[-1]
            metrics.node_expansions += 1
            options = [
                v for v in neighbors(grid, u)
                if v not in seen and math.isfinite(h_mat[v[1]][v[0]])
            ]
            if not options:
                metrics.backtracks += 1
                path.pop()
                continue
            metrics.candidate_evaluations += len(options)

            h_u = h_mat[u[1]][u[0]]
            current_h = 1.0 + h_u
            weights = []
            for candidate in options:
                tau = 1.0 + bonus[edge(u, candidate)]
                h_v = h_mat[candidate[1]][candidate[0]]
                step_cost = octile(u, candidate)
                detour = step_cost + h_v - h_u
                if detour < 0.0:
                    detour = 0.0
                eta = current_h / (1.0 + h_v + detour)
                weights.append((tau ** self.alpha) * (eta ** self.beta))

            v = rng.choices(options, weights=weights, k=1)[0]
            path.append(v)
            seen.add(v)
            if v == goal:
                return path
        return None

    def solve(self, grid, start, goal):
        """Find a valid 8-connected path; total `runtime_ms` honestly includes matrix precomputation."""
        self.metrics = HybridACOMetrics(guidance_mode=self.guidance)
        started = perf_counter_ns()
        try:
            validate_input(grid, start, goal)
            if start == goal:
                return [start]
            if self.ants == 0 or self.rounds == 0:
                return None

            t_pre = perf_counter_ns()
            self._h_matrix = compute_heuristic_matrix(grid, goal, mode=self.guidance)
            self.metrics.precompute_ms = (perf_counter_ns() - t_pre) / 1e6

            if math.isinf(self._h_matrix[start[1]][start[0]]):
                return None
            return self.run_colony(grid, start, goal)
        finally:
            self.metrics.runtime_ms = (perf_counter_ns() - started) / 1e6


def solve(grid, start, goal):
    """Project Contract entry point for Hybrid ACO-A*."""
    return HybridACOAStarSolver().solve(grid, start, goal)
