import copy
import heapq
import itertools
import math
import sys
import unittest
from collections import Counter
from src.aco import ACOSolver, solve
from src.aco.solver import edge, heuristic, neighbors, octile, path_cost
from math import sqrt
from random import Random
from time import perf_counter
from unittest.mock import patch


GRID = [
    [0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
]
START, GOAL = (0, 0), (4, 4)


def independent_neighbors(grid, u):
    # Independent validator: do not call the implementation's neighbors helper.
    x, y = u
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                   (1, 1), (1, -1), (-1, 1), (-1, -1)):
        nx, ny = x + dx, y + dy
        if not (0 <= nx < len(grid[0]) and 0 <= ny < len(grid)):
            continue
        if grid[ny][nx] != 0:
            continue
        if dx and dy and (grid[y][nx] or grid[ny][x]):
            continue
        yield (nx, ny), math.hypot(dx, dy)


def reference_distance(grid, start, goal):
    queue = [(0.0, start)]
    dist = {start: 0.0}
    while queue:
        cost, u = heapq.heappop(queue)
        if cost != dist[u]:
            continue
        if u == goal:
            return cost
        for v, length in independent_neighbors(grid, u):
            candidate = cost + length
            if candidate < dist.get(v, math.inf):
                dist[v] = candidate
                heapq.heappush(queue, (candidate, v))
    return math.inf


# Independent sequential baseline using the per-ant seed scheme.
_REFERENCE_DIAG = sqrt(2)

def _reference_octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (_REFERENCE_DIAG - 1) * min(dx, dy)

def _reference_neighbors(grid, u):
    x, y = u
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            nx, ny = x + dx, y + dy
            if dx == dy == 0:
                continue
            if not (0 <= ny < len(grid) and 0 <= nx < len(grid[0])):
                continue
            if grid[ny][nx]:
                continue
            if dx and dy and (grid[y][nx] or grid[ny][x]):
                continue
            yield (nx, ny)

def _reference_edge(a, b):
    return (a, b) if a < b else (b, a)

def reference_solve(grid, start, goal, *, seed=0, ants=12, rounds=15,
          alpha=1, beta=32, rho=0.2, stats=None):
    t0 = perf_counter()
    if stats is not None:
        stats.update(evaluations=0, improvements=[])
    if start == goal:
        if stats is not None:
            stats["improvements"].append((perf_counter() - t0, 0))
        return [start]

    bonus = Counter()
    best, best_cost = None, float("inf")
    for round_index in range(1, rounds + 1):
        deposit = Counter()
        for ant_index in range(1, ants + 1):
            rng = Random(f"{seed}:{round_index}:{ant_index}")
            path, seen = [start], {start}
            while path:
                u = path[-1]
                options = [v for v in _reference_neighbors(grid, u) if v not in seen]
                if stats is not None:
                    stats["evaluations"] += len(options)
                if not options:
                    path.pop()
                    continue

                weights = []
                for v in options:
                    tau = 1 + bonus[_reference_edge(u, v)]
                    eta = 1 / (1 + _reference_octile(v, goal))
                    weights.append(tau**alpha * eta**beta)
                v = rng.choices(options, weights=weights, k=1)[0]
                path.append(v)
                seen.add(v)
                if v == goal:
                    cost = sum(_reference_octile(a, b) for a, b in zip(path, path[1:]))
                    for a, b in zip(path, path[1:]):
                        deposit[_reference_edge(a, b)] += 10 / cost
                    if cost < best_cost:
                        best, best_cost = path, cost
                        if stats is not None:
                            stats["improvements"].append((perf_counter() - t0, cost))
                    break
        for e in bonus:
            bonus[e] *= 1 - rho
        bonus.update(deposit)
    return best


class SolverTests(unittest.TestCase):
    def assert_valid_path(self, grid, start, goal, path):
        self.assertIsNotNone(path)
        self.assertEqual((path[0], path[-1]), (start, goal))
        self.assertEqual(len(path), len(set(path)))
        measured = 0.0
        for a, b in zip(path, path[1:]):
            choices = dict(independent_neighbors(grid, a))
            self.assertIn(b, choices)
            measured += choices[b]
        self.assertAlmostEqual(measured, path_cost(path))

    def test_octile_and_eta(self):
        self.assertAlmostEqual(octile((1, 2), GOAL), 1 + 2 * math.sqrt(2))
        self.assertAlmostEqual(heuristic((1, 2), GOAL), 1 / (2 + 2 * math.sqrt(2)))
        self.assertEqual(heuristic(GOAL, GOAL), 1.0)

    def test_no_corner_cutting(self):
        self.assertNotIn((1, 1), list(neighbors([[0, 1], [0, 0]], (0, 0))))
        self.assertNotIn((1, 1), list(neighbors([[0, 0], [1, 0]], (0, 0))))
        self.assertIn((1, 1), list(neighbors([[0, 0], [0, 0]], (0, 0))))

    def test_evaporation_only_affects_bonus(self):
        e = edge((0, 0), (1, 0))
        bonus = Counter({e: 2.0})
        ACOSolver(rho=0.2).evaporate_and_deposit(bonus, Counter({e: 5.0}))
        self.assertAlmostEqual(bonus[e], 6.6)
        self.assertAlmostEqual(1 + bonus[e], 7.6)
        ACOSolver(rho=1).evaporate_and_deposit(bonus, Counter())
        self.assertEqual(1 + bonus[e], 1.0)

    def test_start_equals_goal(self):
        self.assertEqual(ACOSolver(ants=0).solve([[0]], (0, 0), (0, 0)), [(0, 0)])

    def test_corridor_longer_than_previous_limit(self):
        grid, start, goal = [[0] * 514], (0, 0), (513, 0)
        path = ACOSolver(ants=1, rounds=1).solve(grid, start, goal)
        self.assertEqual(path, [(x, 0) for x in range(514)])

    def test_backtracking_reaches_goal_after_dead_end(self):
        grid, start, goal = [[0, 0, 0]], (1, 0), (2, 0)
        # With seed 5 and equal weights the ant first walks left, then backtracks.
        solver = ACOSolver(seed=5, ants=1, rounds=1, beta=0)
        with patch("src.aco.solver.neighbors", wraps=neighbors) as visited:
            self.assertEqual(solver.solve(grid, start, goal), [start, goal])
        self.assertEqual([call.args[1] for call in visited.call_args_list], [start, (0, 0), start])
        self.assertEqual(solver.metrics.node_expansions, 3)
        self.assertEqual(solver.metrics.candidate_evaluations, 3)
        self.assertEqual(solver.metrics.backtracks, 1)
        self.assertEqual(solver.metrics.solution_evaluations, 1)
        self.assertEqual(solver.metrics.best_cost_history, [1.0])
        self.assertGreater(solver.metrics.runtime_ms, 0)

    def test_disconnected_ant_exhausts_reachable_cells(self):
        reachable = 514
        grid = [[0] * reachable + [1, 0]]
        solver = ACOSolver(ants=1, rounds=1)
        with patch("src.aco.solver.neighbors", wraps=neighbors) as visited:
            self.assertIsNone(solver.solve(grid, (0, 0), (reachable + 1, 0)))
        self.assertEqual(visited.call_count, 2 * reachable - 1)
        self.assertEqual(solver.metrics.backtracks, reachable)
        self.assertEqual(solver.metrics.solution_evaluations, 0)
        self.assertEqual(solver.metrics.best_cost_history, [None])

    def test_weights_stay_normal_at_parameter_limits(self):
        start, goal = (1_000_000, 0), (0, 0)
        options = [(start[0] - 1, 0), (start[0] + 1, 0)]
        # The prior unscaled heuristic would underflow at this distance.
        self.assertEqual(heuristic(options[0], goal) ** 128, 0.0)
        bonus = Counter({edge(start, options[0]): 2e18})
        solver = ACOSolver(alpha=8, beta=128, q=1_000_000, elite_weight=1_000_000)
        rng = Random(0)
        with patch.object(rng, "choices", wraps=rng.choices) as sample:
            with patch("src.aco.solver.neighbors",
                       side_effect=lambda grid, point: options if point == start else ()):
                self.assertIsNone(solver.construct_ant(None, start, goal, bonus, rng))
        weights = sample.call_args_list[0].kwargs["weights"]
        self.assertTrue(all(math.isfinite(w) and w >= sys.float_info.min for w in weights))
        self.assertTrue(math.isfinite(sum(weights)))

    def test_elitist_deposits_only_on_the_global_best_path(self):
        grid, start, goal = [[0, 0], [0, 0]], (0, 0), (1, 1)
        best = [start, goal]
        rest = [start, (1, 0), goal]
        solver = ACOSolver(ants=2, rounds=2, q=10, elite_weight=3)
        with patch.object(solver, "construct_ant", side_effect=[best, rest, rest, rest]):
            with patch.object(solver, "evaporate_and_deposit",
                              wraps=solver.evaporate_and_deposit) as update:
                self.assertEqual(solver.solve(grid, start, goal), best)
        second_round = update.call_args_list[1].args[1]
        self.assertAlmostEqual(second_round[edge(start, goal)], 30 / _REFERENCE_DIAG)
        self.assertAlmostEqual(second_round[edge(start, (1, 0))], 10)
        self.assertEqual(solver.metrics.solution_evaluations, 4)
        self.assertEqual(solver.metrics.best_cost_history, [_REFERENCE_DIAG, _REFERENCE_DIAG])

    def test_alpha_zero_ablation_ignores_elite_weight(self):
        baseline = ACOSolver(seed=3, alpha=0).solve(GRID, START, GOAL)
        elitist = ACOSolver(seed=3, alpha=0, elite_weight=5).solve(GRID, START, GOAL)
        self.assertEqual(baseline, elitist)

    def test_unique_corridor(self):
        grid = [[0, 0, 0], [1, 1, 0], [0, 0, 0]]
        path = ACOSolver(ants=1, rounds=1).solve(grid, (0, 0), (0, 2))
        self.assert_valid_path(grid, (0, 0), (0, 2), path)
        self.assertEqual(path_cost(path), 6.0)
        self.assertEqual(reference_distance(grid, (0, 0), (0, 2)), 6.0)

    def test_grid_unchanged_and_repeat_seed(self):
        before = copy.deepcopy(GRID)
        solver = ACOSolver(seed=7)
        first = solver.solve(GRID, START, GOAL)
        self.assert_valid_path(GRID, START, GOAL, first)
        self.assertEqual(first, solver.solve(GRID, START, GOAL))
        self.assertEqual(GRID, before)

    def test_matches_per_ant_seed_baseline_30_seeds(self):
        cases = [(GRID, START, GOAL), ([[0] * 4 for _ in range(4)], (0, 0), (3, 3)),
                 ([[0, 1], [1, 0]], (0, 0), (1, 1))]
        for grid, start, goal in cases:
            for seed in range(30):
                with self.subTest(seed=seed, grid=grid):
                    kwargs = dict(seed=seed, ants=3, rounds=3)
                    sequential = ACOSolver(**kwargs).solve(grid, start, goal)
                    self.assertEqual(sequential, reference_solve(grid, start, goal, **kwargs))
                    if sequential is not None:
                        self.assert_valid_path(grid, start, goal, sequential)

    def test_all_128_small_maps_reachability(self):
        # Keep start/goal free; check all 2^7 obstacle layouts on the 3x3 grid.
        cells = [(x, y) for y in range(3) for x in range(3) if (x, y) not in ((0, 0), (2, 2))]
        for mask in itertools.product((0, 1), repeat=7):
            grid = [[0] * 3 for _ in range(3)]
            for (x, y), value in zip(cells, mask):
                grid[y][x] = value
            with self.subTest(mask=mask):
                path = ACOSolver(ants=1, rounds=1).solve(grid, (0, 0), (2, 2))
                exists = math.isfinite(reference_distance(grid, (0, 0), (2, 2)))
                self.assertEqual(path is not None, exists)
                if path is not None:
                    self.assert_valid_path(grid, (0, 0), (2, 2), path)

    def test_wrapper_matches_default_instance(self):
        self.assertEqual(solve(GRID, START, GOAL), ACOSolver().solve(GRID, START, GOAL))

    def test_instances_keep_separate_configuration(self):
        grid = [[0, 0, 0]]
        disabled = ACOSolver(ants=0, rounds=1)
        enabled = ACOSolver(ants=1, rounds=1)
        self.assertIsNone(disabled.solve(grid, (0, 0), (2, 0)))
        self.assertEqual(enabled.solve(grid, (0, 0), (2, 0)), [(0, 0), (1, 0), (2, 0)])
        self.assertIsNone(disabled.solve(grid, (0, 0), (2, 0)))

    def test_reusing_instance_starts_fresh_search(self):
        solver = ACOSolver(seed=7, ants=3, rounds=3)
        first = solver.solve(GRID, START, GOAL)
        history = solver.metrics.best_cost_history
        self.assertEqual(history, sorted(history, reverse=True))
        solver.solve([[0]], (0, 0), (0, 0))
        self.assertEqual(solver.metrics.best_cost_history, [])
        self.assertEqual(solver.metrics.node_expansions, 0)
        self.assertEqual(solver.metrics.solution_evaluations, 0)
        self.assertEqual(first, solver.solve(GRID, START, GOAL))
        self.assertEqual(solver.metrics.best_cost_history, history)

    def test_invalid_input_and_parameters(self):
        for grid, start, goal in [([], (0, 0), (0, 0)), ([[0], [0, 0]], (0, 0), (0, 0)),
                                  ([[2]], (0, 0), (0, 0)), ([[1]], (0, 0), (0, 0)),
                                  ([[0]], (-1, 0), (0, 0))]:
            with self.assertRaises(ValueError):
                solve(grid, start, goal)
        for kwargs in (dict(rho=1.1), dict(beta=-1), dict(beta=129), dict(ants=1.5),
                       dict(ants=1_000_001), dict(rounds=True), dict(alpha=float("nan")),
                       dict(alpha=9), dict(q=-1), dict(q=1e-300), dict(q=1e308),
                       dict(elite_weight=-1), dict(elite_weight=1e-300)):
            with self.assertRaises(ValueError):
                ACOSolver(**kwargs)
        with self.assertRaises(ValueError):
            ACOSolver(alpha=10**400)


if __name__ == "__main__":
    unittest.main()
