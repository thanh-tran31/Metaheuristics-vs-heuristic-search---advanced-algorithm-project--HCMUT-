"""Replay, timing, path validation and movement policies."""
from copy import deepcopy
import json
from math import hypot
import unittest
from unittest.mock import Mock

from experiments.pathfinding_benchmark.benchmark import Environment, SCENARIOS, episode, respond, scenario
from src import astar


class EnvironmentTests(unittest.TestCase):
    def test_snapshots_atomic_events_and_versions(self):
        grid=[[0]*4 for _ in range(3)]
        first=Environment(grid,(0,0),(3,2))
        second=Environment(grid,(0,0),(3,2))
        for env in (first,second):
            env.apply({"add":[(1,0)]})
            env.apply({"remove":[(1,0)],"add":[(2,1)]})
            env.apply({"goal":(0,2)})
            self.assertEqual(env.version,3)
            saved=env.snapshot()
            for event in ({"add":[(-1,1)]},{"remove":[(2,1)],"add":[(0,0)]},
                          {"goal":(2,1)},{"goal":(0,2)}):
                with self.assertRaises(ValueError): env.apply(event)
                self.assertEqual(env.grid,saved)
                self.assertEqual(env.version,3)
            saved[0][0]=1
            self.assertEqual(env.grid[0][0],0)
        self.assertEqual(first.grid,second.grid)
        self.assertEqual(grid,[[0]*4 for _ in range(3)])

    def test_safe_theta_checkpoint(self):
        env=Environment([[0]*7 for _ in range(4)],(0,0),(6,3))
        path=env.advance([(0,0),(6,3)],"theta_star")
        self.assertEqual(env.position,(2,1))
        self.assertAlmostEqual(env.travel,hypot(2,1))
        self.assertEqual(path,[(2,1),(6,3)])
        env.grid[2][3]=1
        with self.assertRaises(ValueError): env.advance(path,"theta_star")
        self.assertAlmostEqual(env.travel,hypot(2,1))
        self.assertEqual(env.collisions,0)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.env=Environment([[0]*5 for _ in range(3)],(0,0),(4,0))
        self.straight=[(i,0) for i in range(5)]

    def test_reuse_and_exact_timing(self):
        solver=Mock(side_effect=AssertionError("unexpected solve"))
        path,r=respond(self.env,self.straight,solver,"astar","reuse",{"add":[(4,2)]},
                       clock=iter([0,1000000,3000000,4000000,5000000]).__next__)
        self.assertEqual(path,self.straight)
        solver.assert_not_called()
        self.assertEqual((r["solve_ms"],r["remaining_ms"],r["response_ms"]),(0,4,5))

    def test_mandatory_blocked_goal_proactive_and_new_path_validation(self):
        for model,old,event,policy in (
            ("aco",self.straight,{"add":[(2,0)]},"reuse"),
            ("theta_star",[(0,0),(4,0)],{"add":[(2,0)]},"reuse"),
            ("astar",self.straight,{"goal":(4,1)},"reuse"),
            ("astar",self.straight,{"remove":[(2,1)]},"always")):
            env=Environment([[0]*5 for _ in range(3)],(0,0),(4,0))
            if "remove" in event: env.grid[1][2]=1
            solver=Mock(return_value=old)
            path,r=respond(env,old,solver,model,policy,event,
                           clock=iter([0,1000000,3000000,7000000,9000000]).__next__)
            solver.assert_called_once()
            self.assertEqual((r["update_ms"],r["remaining_ms"],r["solve_ms"],r["validation_ms"],r["response_ms"]),
                             (1,2,4,2,9))
            self.assertEqual(r["status"],"valid" if policy=="always" else "invalid")

    def test_actual_replay_recovery_and_pending_events(self):
        spec=json.loads(SCENARIOS.read_text())["random"]
        for protocol in ("A","B"):
            summary,rows=episode(spec,"random","D07",protocol,"always","astar",0,"equal",8,.5,{})
            self.assertEqual([r["status"] for r in rows],["valid","none","valid"])
            self.assertEqual(rows[1]["failure"],"unreachable")
            self.assertIsNone(rows[1]["grid_optimal"])
            if protocol=="B":
                self.assertTrue(summary["completed"])
                self.assertEqual(rows[1]["travel"],rows[2]["travel"])
        edited=deepcopy(spec)
        edited["cases"]["D01"][0]["distance"]=999
        summary,rows=episode(edited,"random","D01","B","reuse","astar",0,"equal",8,.5,{})
        self.assertEqual((len(rows),summary["pending"],summary["termination"]),(1,1,"arrived_early"))
        self.assertEqual(summary["travel"],10)

    def test_d01_reuses_known_shared_route(self):
        for model,path in (("astar",self.straight),("aco",self.straight),("theta_star",[(0,0),(4,0)])):
            env=Environment(self.env.grid,(0,0),(4,0))
            _,row=respond(env,path,Mock(side_effect=AssertionError),model,"reuse",{"add":[(2,2)]})
            self.assertTrue(row["reused"])
    def test_controlled_inputs_and_equal_budget_first_call(self):
        spec=json.loads(SCENARIOS.read_text())["maze"]
        runs=[episode(spec,"maze","D04","A","always",a,0,"equal",8,.5,{})[1]
              for a in ("astar","theta_star","aco","adaptive")]
        snapshots=lambda rs:[(r["start"],r["goal"],r["version"],r["grid_optimal"]) for r in rs]
        self.assertTrue(all(snapshots(rs)==snapshots(runs[0]) for rs in runs))
        self.assertEqual(runs[2][0]["length"],runs[3][0]["length"])

    def test_removal_shortcut_reuse_vs_proactive(self):
        grid=[[0,0,0,0,0],[0,0,1,0,0],[0,0,0,0,0]]
        old=astar.solve(grid,(0,1),(4,1))
        results={}
        for policy in ("always","reuse"):
            env=Environment(grid,(0,1),(4,1))
            _,results[policy]=respond(env,old,astar.solve,"astar",policy,{"remove":[(2,1)]})
        self.assertTrue(results["reuse"]["reused"])
        self.assertTrue(results["always"]["called"])
        self.assertLess(results["always"]["length"],results["reuse"]["length"])

    def test_event_at_robot_is_visible_rejection(self):
        solve=Mock()
        _,r=respond(self.env,self.straight,solve,"astar","always",{"add":[(0,0)]})
        self.assertEqual(r["status"],"rejected")
        self.assertEqual(self.env.version,0)
        self.assertEqual(self.env.grid[0][0],0)
        solve.assert_not_called()
