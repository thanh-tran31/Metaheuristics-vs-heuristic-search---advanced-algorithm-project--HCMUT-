import json
import math
from pathlib import Path
import sqlite3
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch

from experiments.pathfinding_benchmark.benchmark import ALGORITHMS, attempt, run, schedule
from experiments.pathfinding_benchmark.dataset import declaration, records
from experiments.pathfinding_benchmark.metrics import comparison, group_cases, summarize
from experiments.pathfinding_benchmark.oracles import visible
from experiments.pathfinding_benchmark.plotting import route_figure
from src.common.parser import MovingAIParser


class FrameworkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.custom = {c["case_id"]:c for c in records("custom")}

    def test_representatives_and_sweeps(self):
        reps = [tc for c in self.custom.values() for tc in c["representative_for"]]
        self.assertEqual(sorted(reps), [f"TC{i:02}" for i in range(1,13)])
        jobs = list(schedule("custom",self.custom.values()))
        self.assertEqual(len(jobs),2020)
        self.assertEqual(len({(c["case_id"],a,cfg,rep) for c,a,cfg,rep,_,_ in jobs}),2020)
        plan = declaration("sweep_plan.json")
        self.assertEqual(plan["seeds"],list(range(30)))
        for cfg in plan["configs"]:
            self.assertTrue(set(cfg["applies_to"]) <= self.custom.keys())
            self.assertEqual(len(cfg["parameters"]),1)

    def test_complete_original_records(self):
        cases = list(records("movingai"))
        self.assertEqual(sum(c["family"]=="random" for c in cases),10225)
        self.assertEqual(sum(c["family"]=="maze" for c in cases),8325)
        self.assertEqual(len({c["case_id"] for c in cases}),18550)
        self.assertEqual(sum(1 for _ in schedule("movingai",cases)),55650)

    def test_direct_los_and_intermediate(self):
        c = self.custom["theta-direct-los-32:0"]
        p = MovingAIParser(c["map"],c["scenario"])
        grid,s,t = p.get_input(c["index"])
        self.assertTrue(visible(grid,s,t))
        self.assertAlmostEqual(c["V"],math.sqrt(85))
        outcome,length,_,path,error,_ = attempt(c,p,"theta_star",{},None)
        self.assertEqual((outcome,error),("found",""))
        self.assertEqual(path,[s,(24,13),t])
        self.assertAlmostEqual(length,9.95405752046296)
        self.assertEqual(grid,p.get_input(c["index"])[0])

    def test_budget_boundary(self):
        c = self.custom["v2-corridor-64:0"]
        self.assertEqual(c["moves"],941)
        p = MovingAIParser(c["map"],c["scenario"])
        for budget,expected in ((940,"none"),(941,"found")):
            result = attempt(c,p,"aco",dict(ants=1,rounds=1,budget=budget),0)
            self.assertEqual(result[0],expected)
            self.assertEqual(result[4],"")

    def test_route_figure_draws_real_waypoint_and_oracle(self):
        c = self.custom["theta-direct-los-32:0"]
        parser = MovingAIParser(c["map"],c["scenario"])
        outcome,length,ms,path,_,_ = attempt(c,parser,"theta_star",{},None)
        sample = dict(algorithm="theta_star",config="default",rep=1,seed=None,
                      outcome=outcome,length=length,ms=ms,path=path)
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp)/"zoom.svg"
            route_figure(file,c,parser.get_input(0)[0],[sample],zoom=True)
            root = ET.parse(file).getroot()
            lines = root.findall("{*}polyline")
            self.assertEqual([len(line.get("points").split()) for line in lines],[3,2])
            self.assertEqual(lines[1].get("stroke-dasharray"),"4 3")
            self.assertIn("(24, 13)",set(root.itertext()))

    def test_missing_lengths_and_matched_cases(self):
        rows=[dict(case_id=cid,algorithm=a,config="default",outcome="found" if length is not None else "none",
                   length=length,ms=2) for cid,a,length in
              [("x","astar",2),("y","astar",4),("x","aco",None),("y","aco",6),("y","aco",None)]]
        stats=group_cases(rows,{c:dict(G=g,V=None) for c,g in (("x",2),("y",4))})
        self.assertIsNone(stats["x","aco","default"]["length"])
        result=comparison(stats,["x","y"],["astar","aco"])["aco"]
        self.assertEqual((result["matched"],result["length"],result["relative"],result["ms"]),(1,6,50,2))
        self.assertAlmostEqual(result["success"],100/3)
        self.assertIsNone(summarize([dict(outcome="found",length=0,ms=1)],0)["gap"])

    def test_resume_skips_exactly_completed_attempts(self):
        cases=[self.custom["theta-direct-los-32:0"]]
        with tempfile.TemporaryDirectory() as tmp:
            args=("custom",cases,["astar"],"default",Path(tmp))
            run(*args,False,False)
            file=Path(tmp)/"custom/ledger.sqlite"
            with sqlite3.connect(file) as db:
                first=db.execute("SELECT * FROM attempts WHERE rep=1").fetchone()
                db.execute("DELETE FROM attempts WHERE rep=5")
            db.close()
            with patch("experiments.pathfinding_benchmark.benchmark.attempt",wraps=attempt) as measure:
                run(*args,True,False)
                self.assertEqual(measure.call_count,1)
            with sqlite3.connect(file) as db:
                self.assertEqual(first,db.execute("SELECT * FROM attempts WHERE rep=1").fetchone())
                self.assertEqual(db.execute("SELECT COUNT(*) FROM attempts").fetchone()[0],5)
                db.execute("UPDATE attempts SET settings=? WHERE rep=1",(json.dumps({"budget":1}),))
            db.close()
            with self.assertRaises(ValueError):
                run(*args,True,False)
