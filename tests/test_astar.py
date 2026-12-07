"""Unit tests for 8-connected A* with Octile heuristic and 1-based Binary Min-Heap."""

from __future__ import annotations

import copy
import math
from pathlib import Path
import random
import unittest

from src.astar import (
    OPEN_LIST_MODES,
    SQRT2,
    AStarSolver,
    BinaryMinHeap,
    ListPriorityQueue,
    analyze_heuristic_properties,
    check_admissibility_and_consistency,
    compare_open_lists,
    compute_heuristic_matrix,
    compute_path_cost,
    get_last_stats,
    is_valid_grid_path,
    left_child_index,
    octile_distance,
    parent_index,
    right_child_index,
    solve,
    solve_with_stats,
)
from src.common.parser import MovingAIParser

DATA_ROOT = Path(__file__).resolve().parents[1] / "data" / "movingai"


class TestAStarContract(unittest.TestCase):
    """Verify strict compliance with the group Project Contract."""

    def test_contract_example_grid(self) -> None:
        """Test the exact example from IO_of_Algo_and_Repo_Format.md."""
        grid = [
            [0, 0, 0, 0, 0],
            [0, 1, 1, 0, 0],
            [0, 0, 1, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
        ]
        grid_copy = copy.deepcopy(grid)
        start, goal = (0, 0), (4, 4)

        path = solve(grid, start, goal)

        self.assertEqual(grid, grid_copy)
        self.assertIsNotNone(path)
        assert path is not None
        self.assertEqual((path[0], path[-1]), (start, goal))
        self.assertTrue(is_valid_grid_path(grid, path, start, goal))

        exact_mat = compute_heuristic_matrix(grid, goal, mode="exact")
        self.assertAlmostEqual(compute_path_cost(path), exact_mat[start[1]][start[0]], places=9)

    def test_start_equals_goal(self) -> None:
        """When start == goal, return [(x, y)] with cost 0."""
        grid = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
        path = solve(grid, (1, 2), (1, 2))
        self.assertEqual(path, [(1, 2)])
        stats = get_last_stats()
        self.assertIsNotNone(stats)
        assert stats is not None
        self.assertEqual(stats.cost, 0.0)
        self.assertEqual(stats.expanded_nodes, 0)

    def test_solver_wrapper_compatibility(self) -> None:
        """Ensure AStarSolver stays compatible with integration benchmarks."""
        solver = AStarSolver()
        self.assertIs(solver.heuristic_fn, octile_distance)
        self.assertEqual((solver.weight, solver.tie_breaking), (1.0, "high_g"))
        self.assertEqual(solver.solve([[0, 0], [0, 0]], (0, 0), (1, 1)), [(0, 0), (1, 1)])

    def test_non_square_grid_and_free_octile_cost(self) -> None:
        """Verify (x, y) = (col, row) indexing and exact Octile length on open grid."""
        rect = [
            [0, 0, 0, 1, 0, 0, 0],
            [0, 1, 0, 0, 0, 1, 0],
            [0, 1, 1, 1, 0, 0, 0],
        ]
        self.assertTrue(is_valid_grid_path(rect, solve(rect, (0, 2), (6, 0)), (0, 2), (6, 0)))

        open_grid = [[0] * 8 for _ in range(6)]
        res = solve_with_stats(open_grid, (1, 1), (6, 4))
        expected = 3 * SQRT2 + 2.0
        self.assertAlmostEqual(res.cost, expected, places=9)
        self.assertAlmostEqual(octile_distance((1, 1), (6, 4)), expected, places=9)

    def test_no_corner_cutting_and_invalid_inputs(self) -> None:
        """Verify no corner-cutting, diagonal pinch, and invalid input guards."""
        res = solve_with_stats([[0, 1], [0, 0]], (0, 0), (1, 1))
        self.assertEqual(res.path, [(0, 0), (0, 1), (1, 1)])
        self.assertAlmostEqual(res.cost, 2.0, places=9)

        self.assertIsNone(solve([[0, 1], [1, 0]], (0, 0), (1, 1)))
        self.assertIsNone(solve([[0, 1], [0, 0]], (1, 0), (1, 1)))
        self.assertIsNone(solve([[0, 1], [0, 0]], (-1, 0), (1, 1)))
        self.assertIsNone(solve([], (0, 0), (0, 0)))
        self.assertIsNone(solve([[True, 0], [0, 0]], (0, 0), (1, 1)))  # type: ignore[list-item]
        self.assertIsNone(solve([[False, 0], [0, 0]], (0, 0), (1, 1)))  # type: ignore[list-item]


class TestOneBasedHeapAndOpenList(unittest.TestCase):
    """Verify 1-based BinaryMinHeap (`i // 2`, `2 * i`, `2 * i + 1`) vs ListPriorityQueue."""

    def test_one_based_index_formulas_and_slide_tree(self) -> None:
        """Verify exact 1..15 array layout and parent/child index formulas."""
        slide_values = [0, 1, 3, 4, 6, 7, 8, 10, 12, 20, 24, 13, 9, 11, 21]
        heap: BinaryMinHeap[int] = BinaryMinHeap()
        for val in slide_values:
            heap.push(val)

        self.assertEqual(len(heap), 15)
        self.assertEqual(heap.data[1:], slide_values)
        self.assertTrue(heap.is_valid())
        self.assertEqual(heap.peek(), 0)

        self.assertEqual(parent_index(8), 4)
        self.assertEqual(parent_index(9), 4)
        self.assertEqual(parent_index(15), 7)
        self.assertEqual(left_child_index(4), 8)
        self.assertEqual(right_child_index(4), 9)
        self.assertEqual(right_child_index(7), 15)

        self.assertEqual([heap.pop() for _ in range(15)], sorted(slide_values))
        self.assertTrue(heap.is_valid())

    def test_heap_matches_list_pq_with_fewer_operations(self) -> None:
        """1-based BinaryMinHeap must match ListPriorityQueue cost with fewer operations."""
        pq: ListPriorityQueue[int] = ListPriorityQueue()
        for val in (7, 2, 9, 1, 5):
            pq.push(val)
        self.assertEqual([pq.pop() for _ in range(5)], [1, 2, 5, 7, 9])

        rng = random.Random(2026)
        for _ in range(25):
            grid = [[1 if rng.random() < 0.25 else 0 for _ in range(16)] for _ in range(16)]
            free = [(x, y) for y in range(16) for x in range(16) if grid[y][x] == 0]
            start, goal = rng.sample(free, 2)

            results = compare_open_lists(grid, start, goal)
            self.assertEqual(tuple(results.keys()), OPEN_LIST_MODES)
            r_heap, r_list = results["heap"], results["list_pq"]
            if math.isinf(r_list.cost):
                self.assertIsNone(r_heap.path)
            else:
                self.assertTrue(is_valid_grid_path(grid, r_heap.path, start, goal))
                self.assertAlmostEqual(r_heap.cost, r_list.cost, places=9)
                self.assertLessEqual(r_heap.expanded_nodes, len(free))
                self.assertLessEqual(r_heap.heap_ops, r_list.heap_ops)


class TestOctilePropertiesAndMovingAI(unittest.TestCase):
    """Verify Octile admissibility/consistency, heuristic matrix, and MovingAI ground truth."""

    def test_octile_admissible_and_consistent(self) -> None:
        """Verify Octile passes both Admissible and Consistent; invalid heuristic fails."""
        grid = [
            [0, 0, 0, 1, 0, 0],
            [0, 1, 0, 1, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 0, 0],
        ]
        goal = (5, 4)
        rep = analyze_heuristic_properties(grid, goal)
        self.assertTrue(rep.is_admissible)
        self.assertTrue(rep.is_consistent)
        self.assertEqual(rep.admissibility_violations, 0)
        self.assertEqual(rep.consistency_violations, 0)

        # Counterexample: overestimating L1 distance fails both properties on 8-grid
        admis_l1, consis_l1 = check_admissibility_and_consistency(
            grid, goal, heuristic_fn=lambda a, b: float(abs(a[0] - b[0]) + abs(a[1] - b[1]))
        )
        self.assertFalse(admis_l1)
        self.assertFalse(consis_l1)

        exact_mat = compute_heuristic_matrix(grid, goal, mode="exact")
        octile_mat = compute_heuristic_matrix(grid, goal, mode="octile")
        self.assertEqual(exact_mat[goal[1]][goal[0]], 0.0)
        self.assertEqual(octile_mat[goal[1]][goal[0]], 0.0)
        self.assertAlmostEqual(exact_mat[0][0], solve_with_stats(grid, (0, 0), goal).cost, places=9)

    def test_movingai_maze_and_random_scenarios(self) -> None:
        """Cross-check A* against MovingAIParser optimal_length on maze and random maps."""
        for family, stem in (("maze", "maze-32-32-2"), ("random", "random-32-32-20")):
            parser = MovingAIParser(
                DATA_ROOT / family / "map" / f"{stem}.map",
                DATA_ROOT / family / "scenarios" / f"{stem}-random-1.scen",
            )
            grid, _, _ = parser.get_input(0)
            for idx in range(parser.scenario_count):
                info = parser.get_scenario_info(idx)
                res = solve_with_stats(grid, info["start"], info["goal"])
                self.assertTrue(is_valid_grid_path(grid, res.path, info["start"], info["goal"]))
                self.assertAlmostEqual(res.cost, info["optimal_length"], delta=1e-6)


if __name__ == "__main__":
    unittest.main()
