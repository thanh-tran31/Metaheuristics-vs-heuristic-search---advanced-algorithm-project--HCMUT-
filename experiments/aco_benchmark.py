"""Measure sequential ACO, Elitist ACO and the alpha=0 ablation."""

import argparse
import cProfile
import json
import platform
import tracemalloc
from dataclasses import asdict, dataclass
from math import dist, sqrt
from pathlib import Path
from statistics import fmean, median, quantiles

from src.aco import ACOSolver
from src.astar.solver import is_valid_grid_path
from src.common.parser import MovingAIParser

ROOT = Path(__file__).resolve().parents[1]
STEMS = {"random": "random-32-32-20", "maze": "maze-32-32-2"}
TUNING = {"random": (37, 135), "maze": (234, 136)}
VALIDATION = {"random": (58, 67), "maze": (252, 151)}
BASELINE = {"ants": 12, "rounds": 15, "alpha": 1, "beta": 32, "rho": 0.2,
            "q": 10, "elite_weight": 0}


@dataclass
class Case:
    identifier: str
    grid: list[list[int]]
    start: tuple[int, int]
    goal: tuple[int, int]
    optimum: float


def movingai_cases(scenario, indices):
    for family, records in indices.items():
        stem = STEMS[family]
        folder = ROOT / "data" / "movingai" / family
        parser = MovingAIParser(folder / "map" / f"{stem}.map",
                                folder / "scenarios" / f"{stem}-random-{scenario}.scen")
        for index in records:
            yield Case(f"{family}:{scenario}:{index}", *parser.get_input(index),
                       parser.get_scenario_info(index)["optimal_length"])


def measure(case, settings, seed):
    solver = ACOSolver(seed=seed, **(BASELINE | settings))
    path = solver.solve(case.grid, case.start, case.goal)
    if not is_valid_grid_path(case.grid, path, case.start, case.goal):
        raise RuntimeError(f"Invalid route on {case.identifier} at seed {seed}")
    length = sum(dist(a, b) for a, b in zip(path, path[1:]))
    gap = 100 * (length / case.optimum - 1)
    if gap < -1e-6:
        raise RuntimeError(f"Route shorter than grid reference on {case.identifier}")
    return {"seed": seed, "length": length, "gap_percent": max(0.0, gap),
            "path": path, **asdict(solver.metrics)}


def summarize(trials):
    metric_names = ("length", "gap_percent", "runtime_ms", "solution_evaluations",
                    "node_expansions", "candidate_evaluations", "backtracks")
    summary = {}
    for name in metric_names:
        q1, middle, q3 = quantiles([row[name] for row in trials], method="inclusive")
        summary[name] = {"median": middle, "q1": q1, "q3": q3}
    histories = [row["best_cost_history"] for row in trials]
    summary["convergence_median"] = [median(round_costs) for round_costs in zip(*histories, strict=True)]
    summary["best"] = min(trials, key=lambda row: row["length"])
    return summary


def run(cases, configurations, seeds):
    batch = []
    for case in cases:
        trials = {name: [] for name, _ in configurations}
        for seed in seeds:
            shift = seed % len(configurations)
            for name, settings in configurations[shift:] + configurations[:shift]:
                trials[name].append(measure(case, settings, seed))
        summaries = {name: summarize(rows) for name, rows in trials.items()}
        batch.append({"id": case.identifier, "start": case.start, "goal": case.goal,
                      "optimum": case.optimum, "seed_count": len(seeds),
                      "summary": summaries, "trials": trials})
        details = ", ".join(f"{name} {stats['gap_percent']['median']:.2f}% gap"
                            for name, stats in summaries.items())
        print(f"{case.identifier} | {details}", flush=True)
    return batch


def diagnostics(cases):
    records = []
    for case in cases:
        args = case.grid, case.start, case.goal
        solver = ACOSolver(seed=0, **BASELINE)
        profiler = cProfile.Profile()
        route = profiler.runcall(solver.solve, *args)
        times = {entry.code: entry.totaltime for entry in profiler.getstats()}
        share = times[ACOSolver.construct_ant.__code__] / times[ACOSolver.solve.__code__]
        tracemalloc.start()
        try:
            assert solver.solve(*args) == route
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        records.append({"id": case.identifier, "seed": 0,
                        "construct_ant_profile_share": share, "python_peak_bytes": peak})
    return records


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, default=ROOT / "output/aco-benchmark/results.json")
    args = cli.parse_args()

    elite_weights = (0, 1, 3, 5)
    tuning_configs = [(f"elite_{weight}", {"elite_weight": weight}) for weight in elite_weights]
    tuning = run(movingai_cases(2, TUNING), tuning_configs, range(5))
    scores = {
        weight: fmean(row["summary"][f"elite_{weight}"]["gap_percent"]["median"] for row in tuning)
        for weight in elite_weights
    }
    selected = min(elite_weights[1:], key=scores.__getitem__)
    print(f"Best positive elite weight on tuning cases: {selected}", flush=True)
    configurations = [
        ("baseline", {}),
        ("elitist", {"elite_weight": selected}),
        ("alpha_zero", {"alpha": 0}),
    ]
    illustrations = run(movingai_cases(1, {"random": (0,), "maze": (0,)}),
                        configurations, range(30))
    validation = run(movingai_cases(3, VALIDATION), configurations, range(30))
    scaling_cases = [Case(f"open:{n}", [[0] * n for _ in range(n)], (0, 0),
                          (n-1, n-1), (n-1) * sqrt(2)) for n in (8, 16, 24, 32)]
    scaling = run(scaling_cases, [("baseline", {})], range(30))
    profile = diagnostics(movingai_cases(1, {"random": (0,), "maze": (0,)}))
    result = {"python": platform.python_version(), "platform": platform.platform(),
              "baseline_settings": BASELINE,
              "tuning_scores": scores, "selected_elite_weight": selected,
              "tuning": tuning, "illustrations": illustrations,
              "validation": validation, "scaling": scaling, "diagnostics": profile}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    print(args.output, flush=True)


if __name__ == "__main__":
    main()
