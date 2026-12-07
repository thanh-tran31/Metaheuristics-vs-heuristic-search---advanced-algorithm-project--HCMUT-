"""Measured attempts -> per-case statistics -> matched comparisons across cases."""
from collections import defaultdict
from statistics import fmean, stdev


def mean(values):
    values = [v for v in values if v is not None]
    return fmean(values) if values else None


def relative(value, baseline):
    if value is None or not baseline:
        return None
    return 100 * (value / baseline - 1)


def summarize(rows, reference):
    lengths = [r["length"] for r in rows if r["outcome"] == "found"]
    avg = mean(lengths)
    total_ms = sum(r["ms"] for r in rows)
    return dict(n=len(rows), valid=len(lengths), success=100*len(lengths)/len(rows),
                length=avg, best=min(lengths, default=None),
                sd=stdev(lengths) if len(lengths)>1 else None,
                ms=total_ms/len(rows), total_s=total_ms/1000, gap=relative(avg, reference))


def group_cases(rows, cases):
    groups = defaultdict(list)
    for row in rows:
        groups[row["case_id"], row["algorithm"], row["config"]].append(row)
    return {key:summarize(sample, cases[key[0]]["V" if key[1]=="theta_star" else "G"])
            for key,sample in groups.items()}


def comparison(stats, ids, algorithms):
    """Equal weight per matched case for length; every measured trial for time/success."""
    common = [cid for cid in ids if all(stats[cid,a,"default"]["valid"] for a in algorithms)]
    result = {}
    for a in algorithms:
        all_cases = [stats[cid,a,"default"] for cid in ids]
        n = sum(r["n"] for r in all_cases)
        valid = sum(r["valid"] for r in all_cases)
        paired = [stats[cid,a,"default"] for cid in common]
        result[a] = dict(n=n, valid=valid, matched=len(common), cases=len(ids),
                         length=mean(r["length"] for r in paired),
                         relative=mean(relative(r["length"],stats[cid,"astar","default"]["length"])
                                       for cid,r in zip(common,paired)),
                         ms=sum(r["total_s"] for r in all_cases)*1000/n, success=100*valid/n)
    return result
