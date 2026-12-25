"""State-level checks for pheromone inheritance on deterministic grids."""
import unittest
from collections import Counter
from copy import deepcopy

from src.aco import ACOSolver
from src.aco.adaptive_solver import AdaptiveACOSolver
from src.aco.solver import edge
from src.common.validation import validate_path


class AdaptiveTests(unittest.TestCase):
    def setUp(self):
        self.grid = [[0]*4 for _ in range(3)]
        self.start, self.goal = (0, 1), (3, 1)
        self.params = dict(seed=7, ants=3, rounds=4)

    def test_first_call_reset_and_isolation(self):
        solver = AdaptiveACOSolver(**self.params)
        untouched = AdaptiveACOSolver(**self.params)
        original = deepcopy(self.grid)
        inputs = self.grid, self.start, self.goal
        expected = ACOSolver(**self.params).solve(*inputs)
        self.assertIsNotNone(expected)
        self.assertEqual(expected, solver.solve(*inputs))
        learned = solver.bonus.copy()
        self.assertTrue(learned)
        self.assertFalse(untouched.bonus)
        solver.rounds = 0  # inspect the inherited state before any new deposit
        self.assertIsNone(solver.solve(*inputs))
        self.assertEqual(learned, solver.bonus)
        self.assertEqual(solver.retained, len(learned))
        solver.rounds = self.params["rounds"]
        solver.reset()
        self.assertFalse(solver.bonus)
        self.assertIsNone(solver.previous_goal)
        self.assertEqual(expected, solver.solve(*inputs))
        self.assertEqual(original, self.grid)

    def test_elite_first_call_matches_upstream_metrics(self):
        options = dict(**self.params, elite_weight=2, beta=2)
        standard, adaptive = ACOSolver(**options), AdaptiveACOSolver(**options)
        inputs = (self.grid, self.start, self.goal)
        self.assertEqual(standard.solve(*inputs), adaptive.solve(*inputs))
        for field in ("node_expansions", "candidate_evaluations", "backtracks",
                      "solution_evaluations", "best_cost_history"):
            self.assertEqual(getattr(standard.metrics, field), getattr(adaptive.metrics, field))

    def test_blocked_endpoints_diagonals_and_opening(self):
        solver = AdaptiveACOSolver(**self.params)
        solver.solve(self.grid, self.start, self.goal)
        diagonal = edge((0,0),(1,1))
        blocked = edge((1,0),(2,0))
        legal = edge((2,1),(3,1))
        solver.bonus = Counter({diagonal:3., blocked:5., legal:7.})
        self.grid[0][1] = 1
        solver.rounds = 0
        solver.solve(self.grid,self.start,self.goal)
        self.assertEqual(solver.bonus,{legal:7.})
        self.assertEqual((solver.retained,solver.invalidated),(1,2))
        self.grid[0][1] = 0
        solver.solve(self.grid,self.start,self.goal)
        self.assertEqual(1+solver.bonus[diagonal],1.)
        self.assertEqual(1+solver.bonus[blocked],1.)
        self.assertEqual(solver.bonus[legal],7.)
        solver.rounds = 4
        path = solver.solve(self.grid,(1,0),self.goal)
        self.assertTrue(validate_path(self.grid,(1,0),self.goal,path,algorithm="aco").is_valid)

    def test_goal_retention_and_dimension_reset(self):
        for factor in (0.,.5,1.):
            solver=AdaptiveACOSolver(goal_retention=factor,**self.params)
            solver.solve(self.grid,self.start,self.goal)
            before=solver.bonus.copy()
            solver.rounds=0
            solver.solve(self.grid,(1,1),(3,2))
            expected={e:factor*v for e,v in before.items() if factor}
            self.assertEqual(expected,dict(solver.bonus))
            # No stale best path or stale endpoints, including a singleton request.
            self.assertEqual(solver.solve([[0]],(0,0),(0,0)),[(0,0)])
            self.assertFalse(solver.bonus)
            self.assertEqual(solver.invalidated,len(expected))
        for factor in (-.1,1.1,float("nan")):
            with self.assertRaises(ValueError):
                AdaptiveACOSolver(goal_retention=factor)

    def test_connected_and_unreachable(self):
        solver=AdaptiveACOSolver(seed=0,ants=1,rounds=1)
        line=[[0,0,0]]
        self.assertEqual(solver.solve(line,(0,0),(2,0)),[(0,0),(1,0),(2,0)])
        self.assertIsNone(solver.solve([[0,1,0]],(0,0),(2,0)))
        self.assertFalse(solver.bonus)
