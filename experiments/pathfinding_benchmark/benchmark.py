"""Serial measurement and per-attempt SQLite checkpoint."""
import argparse
import json
import sqlite3
from contextlib import closing
from pathlib import Path
from time import perf_counter_ns

from src import astar, theta_star
from src.aco import ACOSolver
from src.common.parser import MovingAIParser
from src.common.validation import validate_path
from .dataset import RESULT, close, declaration, records

ALGORITHMS = ("astar", "theta_star", "aco")
SCHEMA = """CREATE TABLE IF NOT EXISTS attempts(
    case_id TEXT, algorithm TEXT, config TEXT, rep INTEGER, seed INTEGER, outcome TEXT,
    length REAL, ms REAL, route TEXT, error TEXT, settings TEXT,
    PRIMARY KEY(case_id, algorithm, config, rep))"""


def schedule(dataset, cases, algorithms=ALGORITHMS, config=None):
    plan = declaration("sweep_plan.json")
    seeds = plan["seeds"]
    configs = plan["configs"]
    names = [item["id"] for item in configs]
    if len(names) != len(set(names)) or "default" in names or not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("Duplicate configuration or empty/repeated seeds")
    if config and config not in ["default", *names]:
        raise ValueError(f"Unknown configuration: {config}")
    for case in cases:
        for algorithm in algorithms:
            options = [("default", {})]
            if dataset == "custom" and algorithm == "aco":
                options.extend((s["id"], s["parameters"]) for s in configs if case["case_id"] in s["applies_to"])
            for name, parameters in options:
                if config and config != name:
                    continue
                if algorithm == "aco":
                    trials = seeds if dataset == "custom" else [0]
                else:
                    trials = [None] * (5 if dataset == "custom" else 1)
                for rep, seed in enumerate(trials, 1):
                    yield case, algorithm, name, rep, seed, parameters


def attempt(case, parser, a, parameters, seed):
    grid,s,t = parser.get_input(case["index"])
    before = [row.copy() for row in grid]
    settings = {}
    if a=="aco":
        solver = ACOSolver(seed=seed,**parameters)
        settings = vars(solver)
        solve = solver.solve
    else:
        solve = astar.solve if a=="astar" else theta_star.solve
    start = perf_counter_ns()
    try:
        path = solve(grid,s,t)
    except Exception as exc:
        end = perf_counter_ns()
        msg = f"{type(exc).__name__}: {exc}"
        if grid!=before:
            msg += " / grid mutation"
        return "error",None,(end-start)/1e6,None,msg,settings
    end = perf_counter_ns()
    ms = (end-start)/1e6
    if grid!=before:
        return "error",None,ms,None,"grid mutation",settings
    checked = validate_path(before,s,t,path,algorithm=a)
    if not checked.is_valid:
        if path is None:
            return "none",None,ms,None,"" if a=="aco" else "connected case unsolved",settings
        return "invalid_path",None,ms,None,", ".join(checked.errors),settings
    length = checked.path_length
    g,v = case["G"],case["V"]
    bad = ((a=="astar" and not close(length,g)) or
           (a=="aco" and length<g and not close(length,g)) or
           (a=="theta_star" and length>g and not close(length,g)) or
           (v is not None and length<v and not close(length,v)))
    return "found",length,ms,path,"reference ordering violation" if bad else "",settings


def run(dataset, cases, algorithms, config, output, resume, dry_run):
    jobs = schedule(dataset, cases, algorithms, config)
    if dry_run:
        print(dataset, sum(1 for _ in jobs), "planned")
        return
    folder = output / dataset
    folder.mkdir(parents=True, exist_ok=True)
    file = folder / "ledger.sqlite"
    if file.exists() and not resume:
        raise ValueError(f"{file} already exists; use --resume or another output directory")
    with closing(sqlite3.connect(file)) as db:
        db.execute(SCHEMA)
        done = {tuple(row[:4]): row[4:] for row in db.execute(
            "SELECT case_id,algorithm,config,rep,seed,settings,error FROM attempts")}
        previous = None
        new = skipped = 0
        for case, a, cfg, rep, seed, parameters in jobs:
            key = (case["case_id"], a, cfg, rep)
            if key in done:
                old_seed, settings, error = done[key]
                expected = vars(ACOSolver(seed=seed, **parameters)) if a=="aco" else {}
                if old_seed != seed or json.loads(settings) != expected or error:
                    raise ValueError(f"Incompatible settings or recorded error at {key}")
                skipped += 1
                continue
            pair = case["map"], case["scenario"]
            if pair != previous:
                parser = MovingAIParser(*pair)
                previous = pair
            outcome,length,ms,path,error,settings = attempt(case, parser, a, parameters, seed)
            with db:
                db.execute("INSERT INTO attempts VALUES(?,?,?,?,?,?,?,?,?,?,?)",
                           (*key, seed, outcome, length, ms, json.dumps(path) if path is not None else None,
                            error, json.dumps(settings)))
            new += 1
            if error:
                raise ValueError(f"{key}: {error}")
        print(dataset, new, "new,", skipped, "resumed")
        if not new and not skipped:
            raise ValueError("No attempts selected")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--dataset", choices=("all","custom","movingai"), default="all")
    cli.add_argument("--full", action="store_true", help="run the full schedule (default)")
    cli.add_argument("--case-id")
    cli.add_argument("--algorithm", choices=ALGORITHMS)
    cli.add_argument("--config")
    cli.add_argument("--output-dir", type=Path, default=RESULT)
    for flag in ("resume", "report-only", "verify-data", "dry-run"):
        cli.add_argument("--"+flag, action="store_true")
    args = cli.parse_args()
    try:
        if args.report_only:
            from .reporting import generate
            generate(args.output_dir)
            return
        for dataset in (("custom","movingai") if args.dataset=="all" else (args.dataset,)):
            cases = list(records(dataset, verify=args.verify_data))
            if args.case_id:
                cases = [c for c in cases if c["case_id"] == args.case_id]
                if not cases:
                    raise ValueError(f"Unknown case in {dataset}: {args.case_id}")
            if args.verify_data:
                print(dataset, len(cases), "verified")
                continue
            run(dataset, cases, [args.algorithm] if args.algorithm else ALGORITHMS, args.config,
                args.output_dir, args.resume, args.dry_run)
    except (ValueError, OSError, sqlite3.Error) as exc:
        cli.exit(1, f"{exc}\n")
