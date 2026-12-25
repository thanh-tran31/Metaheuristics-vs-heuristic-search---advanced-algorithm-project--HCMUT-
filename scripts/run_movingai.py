"""Compare A*, Basic Theta* and ACO on one MovingAI map."""
import argparse
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.pathfinding_benchmark.benchmark import (
    ALGORITHMS, LABEL, MovingAIParser, attempt, comparison, group_cases, movingai_records,
)


def measure(family, limit):
    cases = list(movingai_records([family]))
    total = len(cases)
    if limit and limit > total:
        raise ValueError(f"{family} has only {total} records")
    cases = cases[:limit]
    print(f"MovingAI {family}: {len(cases)}/{total} records, ACO seed 0", flush=True)
    rows = []
    scenario = None
    for index, case in enumerate(cases, 1):
        if case["scenario"] != scenario:
            scenario = case["scenario"]
            parser = MovingAIParser(case["map"], scenario)
        for algorithm in ALGORITHMS:
            seed = 0 if algorithm == "aco" else None
            outcome, length, ms, _, error, _ = attempt(case, parser, algorithm, {}, seed)
            if error:
                raise ValueError(f"{case['case_id']} {algorithm}: {error}")
            rows.append(dict(case_id=case["case_id"], algorithm=algorithm,
                             config="default", outcome=outcome, length=length, ms=ms))
        if index % 100 == 0 or index == len(cases):
            print(f"Completed {index}/{len(cases)} records", flush=True)
    by_id = {case["case_id"]: case for case in cases}
    return comparison(group_cases(rows, by_id), by_id, ALGORITHMS)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--map", required=True, choices=("random", "maze"))
    cli.add_argument("--limit", type=int, help="run the first N records (default: all)")
    args = cli.parse_args()
    if args.limit is not None and args.limit < 1:
        cli.error("--limit must be positive")
    try:
        stats = measure(args.map, args.limit)
    except (OSError, ValueError) as exc:
        cli.exit(1, f"{exc}\n")
    print(f"\n{args.map.upper()} | {stats['astar']['matched']} records solved by all three")
    print(f"{'Algorithm':12} {'Valid/total':>14} {'Success':>10} {'Length':>10} {'vs A*':>10} {'Solve ms':>11}")
    for algorithm, row in stats.items():
        valid = f"{row['valid']}/{row['n']}"
        length = "N/A" if row["length"] is None else f"{row['length']:.3f}"
        gap = "N/A" if row["relative"] is None else f"{row['relative']:+.2f}%"
        print(f"{LABEL[algorithm]:12} {valid:>14} {row['success']:9.2f}% {length:>10} {gap:>10} {row['ms']:11.3f}")
    print("Mean length and gap use shared valid records. Mean solve time uses all trials.")


if __name__ == "__main__":
    main()
