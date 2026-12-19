"""Ant colony optimization with per-instance configuration."""
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from itertools import repeat
from math import exp, log, log1p, sqrt
from random import Random
from sys import float_info

DIAG = sqrt(2)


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
                 alpha=1, beta=32, rho=0.2, q=10.0, workers=10):
        for name, value in (("ants", ants), ("rounds", rounds)):
            if type(value) is not int or value < 0:
                raise ValueError(name + " must be an integer >= 0")
        for name, value in (("alpha", alpha), ("beta", beta), ("rho", rho), ("q", q)):
            if type(value) not in (int, float) or not 0 <= value <= float_info.max:
                raise ValueError(name + " must be a finite nonnegative floating-point value")
        if rho > 1:
            raise ValueError("rho must be in [0, 1]")
        if type(workers) is not int or workers < 1:
            raise ValueError("workers must be an integer >= 1")
        self.seed = seed
        self.ants = ants
        self.rounds = rounds
        self.alpha = alpha
        self.beta = beta
        self.rho = rho
        self.q = q
        self.workers = workers

    def log_weights(self, u, options, goal, bonus, bonus_scale):
        """Normalize relative weights before exponentiating extreme scores."""
        exponent_scale = max(1.0, self.alpha, self.beta)
        alpha = self.alpha / exponent_scale
        beta = self.beta / exponent_scale
        log_terms = []
        for v in options:
            pheromone = bonus[edge(u, v)]
            if bonus_scale == 1.0:
                log_tau = log1p(pheromone)
            elif pheromone:
                log_tau = log(bonus_scale) + log(pheromone + 1.0 / bonus_scale)
            else:
                log_tau = 0.0
            log_terms.append((log_tau, log1p(octile(v, goal))))
        reference_tau, reference_distance = max(
            log_terms, key=lambda terms: alpha * terms[0] - beta * terms[1]
        )
        # Subtract each term separately so a large common heuristic term
        # cannot erase the pheromone difference between equally distant cells.
        differences = [
            alpha * (log_tau - reference_tau) - beta * (distance - reference_distance)
            for log_tau, distance in log_terms
        ]
        highest = max(differences)
        return [exp((difference - highest) * exponent_scale) for difference in differences]

    def construct_ant(self, grid, start, goal, bonus, rng, bonus_scale=1.0):
        """Build one ant's path; solve handles start == goal separately."""
        path = [start]
        seen = {start}
        # Each reachable cell enters the stack at most once. Starting with one
        # cell gives at most V - 1 pushes and V pops for V reachable cells.
        while path:
            u = path[-1]
            options = [v for v in neighbors(grid, u) if v not in seen]
            if not options:
                path.pop()
                continue
            if bonus_scale == 1.0:
                try:
                    weights = []
                    for v in options:
                        tau = 1.0 + bonus[edge(u, v)]
                        eta = heuristic(v, goal)
                        weights.append(tau ** self.alpha * eta ** self.beta)
                    if all(weights):
                        v = rng.choices(options, weights=weights, k=1)[0]
                    else:
                        weights = None
                except (OverflowError, ValueError):
                    weights = None
            else:
                weights = None
            if weights is None:
                weights = self.log_weights(u, options, goal, bonus, bonus_scale)
                v = rng.choices(options, weights=weights, k=1)[0]
            path.append(v)
            seen.add(v)
            if v == goal:
                return path
        return None

    def evaporate_and_deposit(self, bonus, deposit):
        """Evaporate only the bonus, then add this round's deposits in place."""
        for e in bonus:
            bonus[e] *= 1.0 - self.rho
        bonus.update(deposit)

    def solve(self, grid, start, goal):
        """Return the best path found by the colony, or None."""
        validate_input(grid, start, goal)
        if start == goal:
            return [start]
        if self.ants == 0 or self.rounds == 0:
            return None
        worker_count = min(self.workers, self.ants)
        if worker_count == 1:
            return self.run_colony(grid, start, goal)
        with ThreadPoolExecutor(max_workers=worker_count) as pool:
            return self.run_colony(grid, start, goal, pool)

    def run_colony(self, grid, start, goal, pool=None):
        """Update pheromone only after consuming all ants in a fixed order."""
        bonus = Counter()
        best = None
        best_cost = float("inf")
        map_ants = map if pool is None else pool.map
        # An edge can receive at most q from each ant. Store the bonus in
        # units of q when accumulating those deposits could overflow.
        bonus_scale = 1.0
        if self.q > 1.0 and self.ants * self.rounds > (float_info.max / 2) / self.q:
            bonus_scale = self.q
        deposit_rate = self.q / bonus_scale
        for round_index in range(1, self.rounds + 1):
            rngs = (Random(f"{self.seed}:{round_index}:{ant_index}")
                    for ant_index in range(1, self.ants + 1))
            paths = map_ants(self.construct_ant, repeat(grid), repeat(start),
                             repeat(goal), repeat(bonus), rngs, repeat(bonus_scale))
            deposit = Counter()
            for path in paths:
                if path is None:
                    continue
                cost = path_cost(path)
                amount = deposit_rate / cost
                for a, b in zip(path, path[1:]):
                    deposit[edge(a, b)] += amount
                if cost < best_cost:
                    best = path
                    best_cost = cost
            self.evaporate_and_deposit(bonus, deposit)
        return best


def solve(grid, start, goal):
    return ACOSolver().solve(grid, start, goal)
