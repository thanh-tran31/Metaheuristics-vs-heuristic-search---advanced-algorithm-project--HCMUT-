"""Unit tests for Hybrid ACO-A* (`src/hybrid/aco_astar.py`)."""

from __future__ import annotations

from copy import deepcopy
import math
from pathlib import Path
import unittest

from src import astar
from src.aco import ACOSolver
from src.common.parser import MovingAIParser
from src.hybrid import HybridACOAStarSolver, solve

DATA_ROOT = Path(__file__).resolve().parents[1] / "data" / "movingai"


class TestHybridACOAStar(unittest.TestCase):
    """Verify contract compliance, determinism, and maze improvement over vanilla ACO."""

    def test_contract_basics_and_no_mutation(self) -> None:
        """Verify valid output, start==goal, unreachable grid, and immutability."""
        grid = [
            [0, 0, 1, 0, 0],
            [0, 0, 1, 0, 0],
            [0, 0, 1, 0, 0],
            [0, 0, 0, 0, 0],
        ]
        before = deepcopy(grid)
        path = solve(grid, (0, 0), (4, 0))
        self.assertEqual(grid, before)
        self.assertTrue(astar.is_valid_grid_path(before, path, (0, 0), (4, 0)))
        self.assertAlmostEqual(
            astar.compute_path_cost(path),
            astar.compute_path_cost(astar.solve(before, (0, 0), (4, 0))),
            places=6,
        )

        self.assertEqual(solve(grid, (1, 1), (1, 1)), [(1, 1)])
        disconnected = [[0, 1, 0], [0, 1, 0]]
        self.assertIsNone(solve(disconnected, (0, 0), (2, 0)))

    def test_seed_reproducibility_and_metrics(self) -> None:
        """Reusing or re-instantiating with the same seed must produce identical paths."""
        parser = MovingAIParser(
            DATA_ROOT / "maze" / "map" / "maze-32-32-2.map",
            DATA_ROOT / "maze" / "scenarios" / "maze-32-32-2-random-1.scen",
        )
        grid, start, goal = parser.get_input(0)
        s1 = HybridACOAStarSolver(seed=0)
        p1 = s1.solve(grid, start, goal)
        p2 = s1.solve(grid, start, goal)
        p3 = HybridACOAStarSolver(seed=0).solve(grid, start, goal)

        self.assertIsNotNone(p1)
        self.assertEqual(p1, p2)
        self.assertEqual(p1, p3)
        self.assertGreater(s1.metrics.precompute_ms, 0.0)
        self.assertGreaterEqual(s1.metrics.runtime_ms, s1.metrics.precompute_ms)
        self.assertEqual(s1.metrics.solution_evaluations, s1.ants * s1.rounds)

    def test_maze_significantly_outperforms_vanilla_aco(self) -> None:
        """On MovingAI maze-32-32-2 record 0, Hybrid ACO-A* should beat vanilla ACO."""
        parser = MovingAIParser(
            DATA_ROOT / "maze" / "map" / "maze-32-32-2.map",
            DATA_ROOT / "maze" / "scenarios" / "maze-32-32-2-random-1.scen",
        )
        grid, start, goal = parser.get_input(0)
        opt = parser.get_scenario_info(0)["optimal_length"]

        aco = ACOSolver(seed=0)
        hybrid = HybridACOAStarSolver(seed=0)
        p_aco = aco.solve(grid, start, goal)
        p_hyb = hybrid.solve(grid, start, goal)

        self.assertTrue(astar.is_valid_grid_path(grid, p_aco, start, goal))
        self.assertTrue(astar.is_valid_grid_path(grid, p_hyb, start, goal))
        len_aco = astar.compute_path_cost(p_aco)
        len_hyb = astar.compute_path_cost(p_hyb)

        self.assertGreaterEqual(len_hyb + 1e-6, opt)
        self.assertLess(len_hyb, len_aco)
        self.assertLess(hybrid.metrics.backtracks, aco.metrics.backtracks)

    def test_invalid_guidance_raises(self) -> None:
        with self.assertRaises(ValueError):
            HybridACOAStarSolver(guidance="unknown")


if __name__ == "__main__":
    unittest.main()
