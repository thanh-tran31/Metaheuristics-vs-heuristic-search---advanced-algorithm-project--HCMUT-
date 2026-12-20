"""Compare Hybrid ACO-A* against vanilla ACO & Elitist ACO across 30 seeds per case.

Run from repository root (`msc_project_all`):
    python3 -m experiments.hybrid_aco_astar_benchmark
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from statistics import fmean, median, quantiles, stdev

from src import astar
from src.aco import ACOSolver
from src.common.parser import MovingAIParser
from src.hybrid import HybridACOAStarSolver

ROOT = Path(__file__).resolve().parents[1]
DATA_MOVINGAI = ROOT / "data" / "movingai"
DATA_CUSTOM = ROOT / "experiments" / "pathfinding_benchmark" / "data" / "custom"
OUT_JSON = ROOT / "experiments" / "hybrid_aco_astar_results.json"

BASELINE_PARAMS = {
    "ants": 12,
    "rounds": 15,
    "alpha": 1,
    "beta": 32,
    "rho": 0.2,
    "q": 10.0,
}


def wilcoxon_signed_rank(x: list[float], y: list[float]) -> dict[str, float]:
    """Two-sided Wilcoxon signed-rank test (normal approximation with tie correction)."""
    diffs = [a - b for a, b in zip(x, y) if abs(a - b) > 1e-12]
    n = len(diffs)
    if n == 0:
        return {"n_nonzero": 0, "z": 0.0, "p_value": 1.0}
    abs_d = sorted((abs(d), d) for d in diffs)
    ranks = [0.0] * n
    tie_sum = 0.0
    i = 0
    while i < n:
        j = i + 1
        while j < n and abs(abs_d[j][0] - abs_d[i][0]) <= 1e-12:
            j += 1
        avg_r = 0.5 * (i + 1 + j)
        for k in range(i, j):
            ranks[k] = avg_r
        t = j - i
        if t > 1:
            tie_sum += t**3 - t
        i = j
    w_plus = sum(r for r, (_, d) in zip(ranks, abs_d) if d > 0)
    w_minus = sum(r for r, (_, d) in zip(ranks, abs_d) if d < 0)
    w = min(w_plus, w_minus)
    mean_w = n * (n + 1) / 4.0
    var_w = (n * (n + 1) * (2 * n + 1) - 0.5 * tie_sum) / 24.0
    if var_w <= 0:
        return {"n_nonzero": n, "z": 0.0, "p_value": 1.0}
    z = (w - mean_w) / math.sqrt(var_w)
    return {"n_nonzero": n, "z": z, "p_value": math.erfc(abs(z) / math.sqrt(2.0))}


def load_cases() -> list[tuple[str, str, list[list[int]], tuple[int, int], tuple[int, int], float]]:
    cases = []
    # Exact 6 MovingAI cases from Thien's experiments/aco_benchmark.py (illustrations + validation)
    specs = [
        ("random:1:0", "random", "random-32-32-20", 1, 0),
        ("random:3:58", "random", "random-32-32-20", 3, 58),
        ("random:3:67", "random", "random-32-32-20", 3, 67),
        ("maze:1:0", "maze", "maze-32-32-2", 1, 0),
        ("maze:3:252", "maze", "maze-32-32-2", 3, 252),
        ("maze:3:151", "maze", "maze-32-32-2", 3, 151),
    ]
    for cid, fam, stem, scen_no, idx in specs:
        p = MovingAIParser(
            DATA_MOVINGAI / fam / "map" / f"{stem}.map",
            DATA_MOVINGAI / fam / "scenarios" / f"{stem}-random-{scen_no}.scen",
        )
        grid, s, g = p.get_input(idx)
        opt = p.get_scenario_info(idx)["optimal_length"]
        cases.append((cid, fam, grid, s, g, opt))

    # 3 hard Custom maps from Minh's pathfinding_benchmark (included when present)
    if DATA_CUSTOM.exists():
        for stem in ("v2-barriers-32", "v2-clutter-64", "density-64-1-30"):
            map_f = DATA_CUSTOM / f"{stem}.map"
            scen_f = DATA_CUSTOM / f"{stem}.scen"
            if map_f.exists() and scen_f.exists():
                p = MovingAIParser(map_f, scen_f)
                grid, s, g = p.get_input(0)
                opt = astar.solve_with_stats(grid, s, g).cost
                cases.append((f"{stem}:0", "custom", grid, s, g, opt))
    return cases


def stats_summary(vals: list[float]) -> dict[str, float]:
    q1, med, q3 = quantiles(vals, method="inclusive")
    return {
        "mean": fmean(vals),
        "sd": stdev(vals) if len(vals) > 1 else 0.0,
        "median": med,
        "q1": q1,
        "q3": q3,
        "iqr": q3 - q1,
        "min": min(vals),
    }


def main() -> int:
    cases = load_cases()
    seeds = list(range(30))
    configs = [
        ("aco_baseline", lambda seed: ACOSolver(seed=seed, elite_weight=0, **BASELINE_PARAMS)),
        ("aco_elitist", lambda seed: ACOSolver(seed=seed, elite_weight=3, **BASELINE_PARAMS)),
        ("hybrid_base", lambda seed: HybridACOAStarSolver(seed=seed, elite_weight=0, guidance="exact", **BASELINE_PARAMS)),
        ("hybrid_elitist", lambda seed: HybridACOAStarSolver(seed=seed, elite_weight=3, guidance="exact", **BASELINE_PARAMS)),
    ]

    all_out: dict[str, object] = {"seeds": len(seeds), "cases": []}
    print(f"{'Case':18} {'Opt':>7} | {'Solver':14} | {'Gap Med(IQR)%':>16} | {'Mean±SD%':>13} | {'Expansions':>10} | {'Backtr':>8} | {'Time(ms)':>9} | {'Pre(ms)':>7}")
    print("-" * 124)

    pooled_gap: dict[str, list[float]] = {name: [] for name, _ in configs}
    pooled_ms: dict[str, list[float]] = {name: [] for name, _ in configs}
    pooled_exp: dict[str, list[float]] = {name: [] for name, _ in configs}
    pooled_bt: dict[str, list[float]] = {name: [] for name, _ in configs}

    for cid, fam, grid, s, g, opt in cases:
        a_res = astar.solve_with_stats(grid, s, g)
        case_rec: dict[str, object] = {
            "id": cid,
            "family": fam,
            "optimal_length": opt,
            "astar_ms": a_res.runtime_ms,
            "astar_expanded": a_res.expanded_nodes,
            "solvers": {},
        }
        per_solver_gaps: dict[str, list[float]] = {}
        per_solver_ms: dict[str, list[float]] = {}

        for name, make_solver in configs:
            gaps, times, exps, bts, pres = [], [], [], [], []
            for seed in seeds:
                solver = make_solver(seed)
                path = solver.solve(grid, s, g)
                if not astar.is_valid_grid_path(grid, path, s, g):
                    raise RuntimeError(f"Invalid path for {name} on {cid} seed={seed}")
                length = astar.compute_path_cost(path)
                gap = max(0.0, 100.0 * (length / opt - 1.0))
                gaps.append(gap)
                times.append(solver.metrics.runtime_ms)
                exps.append(float(solver.metrics.node_expansions))
                bts.append(float(solver.metrics.backtracks))
                pres.append(float(getattr(solver.metrics, "precompute_ms", 0.0)))

            per_solver_gaps[name] = gaps
            per_solver_ms[name] = times
            pooled_gap[name].extend(gaps)
            pooled_ms[name].extend(times)
            pooled_exp[name].extend(exps)
            pooled_bt[name].extend(bts)

            gs = stats_summary(gaps)
            ts = stats_summary(times)
            es = stats_summary(exps)
            bs = stats_summary(bts)
            ps = stats_summary(pres)
            case_rec["solvers"][name] = {
                "gap_pct": gs,
                "runtime_ms": ts,
                "node_expansions": es,
                "backtracks": bs,
                "precompute_ms": ps,
            }
            print(
                f"{cid:18} {opt:7.2f} | {name:14} | "
                f"{gs['median']:6.2f}% ({gs['iqr']:5.2f}%) | "
                f"{gs['mean']:5.2f}±{gs['sd']:5.2f}% | "
                f"{es['median']:10.0f} | {bs['median']:8.0f} | "
                f"{ts['median']:9.2f} | {ps['median']:7.2f}"
            )

        w_gap = wilcoxon_signed_rank(per_solver_gaps["hybrid_base"], per_solver_gaps["aco_baseline"])
        w_ms = wilcoxon_signed_rank(per_solver_ms["hybrid_base"], per_solver_ms["aco_baseline"])
        case_rec["wilcoxon_hybrid_vs_aco_base"] = {"gap": w_gap, "runtime_ms": w_ms}
        all_out["cases"].append(case_rec)
        print(f"  -> Wilcoxon (hybrid_base vs aco_baseline): gap z={w_gap['z']:.2f} (p={w_gap['p_value']:.2e}), time z={w_ms['z']:.2f} (p={w_ms['p_value']:.2e})")
        print("-" * 124)

    print("\n=== POOLED SUMMARY ACROSS ALL 9 CASES (270 SEEDS PER SOLVER) ===")
    pooled_summary = {}
    for name, _ in configs:
        gs = stats_summary(pooled_gap[name])
        ts = stats_summary(pooled_ms[name])
        es = stats_summary(pooled_exp[name])
        bs = stats_summary(pooled_bt[name])
        pooled_summary[name] = {"gap_pct": gs, "runtime_ms": ts, "node_expansions": es, "backtracks": bs}
        print(
            f"  {name:14}: Gap med={gs['median']:5.2f}% (mean={gs['mean']:5.2f}%), "
            f"Time med={ts['median']:6.2f}ms (mean={ts['mean']:6.2f}ms), "
            f"Expansions med={es['median']:7.0f}, Backtracks med={bs['median']:6.0f}"
        )

    w_pool_gap = wilcoxon_signed_rank(pooled_gap["hybrid_base"], pooled_gap["aco_baseline"])
    w_pool_ms = wilcoxon_signed_rank(pooled_ms["hybrid_base"], pooled_ms["aco_baseline"])
    w_pool_el = wilcoxon_signed_rank(pooled_gap["hybrid_elitist"], pooled_gap["aco_elitist"])
    all_out["pooled"] = pooled_summary
    all_out["wilcoxon_pooled"] = {
        "hybrid_base_vs_aco_baseline_gap": w_pool_gap,
        "hybrid_base_vs_aco_baseline_ms": w_pool_ms,
        "hybrid_elitist_vs_aco_elitist_gap": w_pool_el,
    }
    print(f"  Wilcoxon pooled (hybrid_base vs aco_baseline): gap z={w_pool_gap['z']:.2f} (p={w_pool_gap['p_value']:.2e}), ms z={w_pool_ms['z']:.2f} (p={w_pool_ms['p_value']:.2e})")
    print(f"  Wilcoxon pooled (hybrid_elitist vs aco_elitist): gap z={w_pool_el['z']:.2f} (p={w_pool_el['p_value']:.2e})")

    OUT_JSON.write_text(json.dumps(all_out, indent=2), encoding="utf-8")
    print(f"\nSaved results to {OUT_JSON}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
