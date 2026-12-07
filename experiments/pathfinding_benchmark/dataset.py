"""Read experiment declarations and enumerate the original parser's records."""
import json
import math
from functools import lru_cache
from pathlib import Path

from src.common.parser import MovingAIParser
from .oracles import grid_graph, grid_references, visibility_reference

PACKAGE = Path(__file__).resolve().parent
ROOT = PACKAGE.parents[1]
CASES = PACKAGE / "cases"
RESULT = PACKAGE / "result"
CUSTOM = PACKAGE / "data/custom"


def declaration(name):
    return json.loads((CASES / name).read_text(encoding="utf-8"))


def close(a, b):
    return math.isclose(a, b, rel_tol=1e-7, abs_tol=1e-6)


def custom_file(name):
    path = (CUSTOM / name).resolve()
    if not path.is_relative_to(CUSTOM.resolve()):
        raise ValueError(f"Invalid custom path: {name}")
    return path


def records(dataset, verify=False):
    if dataset == "custom":
        specs = declaration("custom_cases.json")
        if len({s["id"] for s in specs}) != len(specs):
            raise ValueError("Duplicate custom case ID")
        for s in specs:
            mp, sp = custom_file(s["map_path"]), custom_file(s["scenario_path"])
            parser = MovingAIParser(mp, sp)
            yield describe(mp, sp, parser, s["scenario_index"], s["id"], s["family"], s)
        return

    for family, stem in (("random","random-32-32-20"), ("maze","maze-32-32-2")):
        folder = ROOT / "data/movingai" / family
        mp = folder / "map" / (stem + ".map")
        files = sorted((folder / "scenarios").glob("*.scen"))
        expected = {f"{stem}-random-{i}.scen" for i in range(1,26)}
        if {p.name for p in files} != expected:
            raise ValueError(f"{family}: expected all 25 original scenario files")
        count = 0
        for sp in files:
            parser = MovingAIParser(mp, sp)
            count += parser.scenario_count
            for i in range(parser.scenario_count):
                cid = f"{sp.relative_to(ROOT).as_posix()}:{i}"
                row = describe(mp, sp, parser, i, cid, family)
                if verify:
                    g, _ = reference(mp, sp, tuple(row["start"]))
                    if not close(g[tuple(row["goal"])], row["G"]):
                        raise ValueError(f"Grid reference differs: {cid}")
                yield row
        if count != {"random":10225, "maze":8325}[family]:
            raise ValueError(f"{family}: unexpected number of records ({count})")


@lru_cache(maxsize=4)
def parsed_graph(mp, sp):
    return grid_graph(MovingAIParser(mp, sp).get_input(0)[0])


def reference(mp, sp, start):
    return grid_references(parsed_graph(mp, sp), start)


def describe(mp, sp, parser, index, cid, family, spec=None):
    info = parser.get_scenario_info(index)
    s, t = info["start"], info["goal"]
    row = dict(case_id=cid, family=family, map=mp, scenario=sp, index=index,
               width=parser.width, height=parser.height, start=s, goal=t,
               G=info["optimal_length"], V=None, oracle_route=None)
    if spec is not None:
        grid = parser.get_input(index)[0]
        dist, moves = reference(mp, sp, s)
        if not close(dist[t], row["G"]):
            raise ValueError(f"Grid reference differs: {cid}")
        row.update(G=dist[t], moves=moves[t], density=sum(map(sum,grid))/(parser.width*parser.height),
                   representative_for=spec["representative_for"])
        if spec["visibility_witness"]:
            row["V"], row["oracle_route"] = visibility_reference(
                grid, s, t, list(map(tuple, spec["visibility_witness"])))
    return row
