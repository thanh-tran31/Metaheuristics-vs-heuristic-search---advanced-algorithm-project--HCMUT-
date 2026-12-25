"""Pathfinding experiments, reference calculations, figures and reports."""
import argparse
import csv
import json
import math
import platform
import sqlite3
import statistics as st
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict, deque
from contextlib import closing
from fractions import Fraction
from functools import lru_cache, partial
from heapq import heappop, heappush
from math import dist, gcd
from pathlib import Path
from statistics import fmean, stdev
from time import perf_counter_ns
from xml.etree.ElementTree import Element, SubElement, ElementTree
from src import astar, theta_star
from src.aco import ACOSolver
from src.aco.adaptive_solver import AdaptiveACOSolver
from src.aco.solver import validate_input
from src.common.parser import MovingAIParser
from src.common.validation import calculate_path_length, validate_path


def grid_graph(grid):
    graph = {}
    for y, row in enumerate(grid):
        for x, cell in enumerate(row):
            if cell:
                continue
            edges = []
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    a, b = x+dx, y+dy
                    if (dx or dy) and 0 <= a < len(row) and 0 <= b < len(grid) and not grid[b][a]:
                        if not (dx and dy and (grid[y][a] or grid[b][x])):
                            edges.append(((a, b), math.hypot(dx, dy)))
            graph[x,y] = edges
    return graph


def grid_references(graph, start):
    distance = {start: 0.0}
    queue = [(0., start)]
    while queue:
        cost, u = heappop(queue)
        if cost != distance[u]:
            continue
        for v, step in graph[u]:
            if cost+step < distance.get(v, math.inf):
                distance[v] = cost+step
                heappush(queue, (cost+step, v))
    moves = {start: 0}
    frontier = deque([start])
    while frontier:
        u = frontier.popleft()
        for v, _ in graph[u]:
            if v not in moves:
                moves[v] = moves[u]+1
                frontier.append(v)
    return distance, moves


def visible(grid, a, b):
    """Clip the segment to each closed obstacle square with exact rational bounds."""
    for y in range(min(a[1], b[1]), max(a[1], b[1])+1):
        for x in range(min(a[0], b[0]), max(a[0], b[0])+1):
            if not grid[y][x]:
                continue
            lo, hi = 0, 1
            for p, q, c in zip(a, b, (x,y)):
                delta = 2*(q-p)
                left, right = 2*(c-p)-1, 2*(c-p)+1
                if delta:
                    enter, leave = sorted((Fraction(left, delta), Fraction(right, delta)))
                    lo, hi = max(lo, enter), min(hi, leave)
                    if lo > hi:
                        break
                elif left > 0 or right < 0:
                    break
            else:
                return False
    return True


def visibility_reference(grid, start, goal, witness):
    if visible(grid, start, goal):
        return math.dist(start,goal), [start,goal]
    if witness[0] != start or witness[-1] != goal or not all(
            visible(grid,a,b) for a,b in zip(witness,witness[1:])):
        raise ValueError("Illegal upper-bound witness")
    upper = sum(math.dist(a,b) for a,b in zip(witness,witness[1:])) + 1e-7
    points = [p for p in grid_graph(grid) if math.dist(start,p)+math.dist(p,goal) <= upper]
    dist, parent, queue = {start:0.}, {}, [(0.,start)]
    while queue:
        cost,u = heappop(queue)
        if cost != dist[u]:
            continue
        if u == goal:
            route = [goal]
            while route[-1] != start:
                route.append(parent[route[-1]])
            return cost, route[::-1]
        for v in points:
            next_cost = cost+math.dist(u,v)
            if next_cost < dist.get(v,math.inf) and next_cost+math.dist(v,goal) <= upper and visible(grid,u,v):
                dist[v],parent[v] = next_cost,u
                heappush(queue,(next_cost,v))
    raise ValueError("No certified visibility path")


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

    yield from movingai_records(verify=verify)


def movingai_records(families=("random", "maze"), verify=False):
    stems = {"random": "random-32-32-20", "maze": "maze-32-32-2"}
    for family in families:
        stem = stems[family]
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


COLORS={"astar":"#205eaf","theta_star":"#10796c","aco":"#ad500b"}
LABEL={"astar":"A*","theta_star":"Theta*","aco":"ACO"}


def child(root,tag,**attrs):
    return ET.SubElement(root,tag,{k.replace("_","-"):str(v) for k,v in attrs.items()})


def label(root,x,y,value,**attrs):
    child(root,"text",x=x,y=y,**attrs).text=str(value)


def canvas(w,h,title):
    root=ET.Element("svg",xmlns="http://www.w3.org/2000/svg",viewBox=f"0 0 {w} {h}",
                    attrib={"font-family":"system-ui,sans-serif","font-size":"13"})
    child(root,"title").text=title
    child(root,"rect",width=w,height=h,fill="white")
    label(root,12,23,title,font_weight="bold")
    return root


def route_figure(file,case,grid,samples,zoom=False):
    x0=y0=0
    x1,y1=case["width"],case["height"]
    if zoom:
        x0,x1,y0,y1=19,27,6,20
    w=300
    scale=min(248/(x1-x0),248/(y1-y0))
    columns=min(3,len(samples))
    height=365*math.ceil(len(samples)/columns)+27
    root=canvas(w*columns,height,case["case_id"]+(" · chi tiết LOS" if zoom else ""))
    for i,r in enumerate(samples):
        offset=(i//columns)*365
        left,top=(i%columns)*w+18,62+offset
        def coord(p):
            return left+(p[0]-x0+.5)*scale,top+(p[1]-y0+.5)*scale
        label(root,left,46+offset,f"{LABEL[r['algorithm']]} · {r['config']} · "+(
            f"seed {r['seed']}" if r['seed'] is not None else f"lần {r['rep']}"))
        child(root,"rect",x=left,y=top,width=(x1-x0)*scale,height=(y1-y0)*scale,fill="#edf2f4")
        for y in range(y0,y1):
            for x in range(x0,x1):
                if grid[y][x]:
                    child(root,"rect",x=left+(x-x0)*scale,y=top+(y-y0)*scale,
                          width=scale,height=scale,fill="#465563")
        for route,col,dash in ((r["path"],COLORS[r["algorithm"]],"none"),
                               (case["oracle_route"],"#85359d","4 3")):
            if route:
                pts=" ".join(f"{x:.2f},{y:.2f}" for x,y in map(coord,route))
                child(root,"polyline",points=pts,fill="none",stroke=col,stroke_width=2,stroke_dasharray=dash)
        for p,col in ((case["start"],"#175722"),(case["goal"],"#b52947")):
            x,y=coord(p)
            child(root,"circle",cx=x,cy=y,r=3.3,fill=col,stroke="white")
        if zoom and r["algorithm"]=="theta_star" and r["path"]:
            for obstacle in ((23,14),(22,16)):
                x,y=coord(obstacle)
                label(root,x-10,y+4,tuple(obstacle),text_anchor="end",fill="#465563")
            for p in r["path"][1:-1]:
                x,y=coord(p)
                label(root,x+4,y,tuple(p),fill=COLORS["theta_star"])
        length="—" if r["length"] is None else f"{r['length']:.3f}"
        label(root,left,330+offset,f"{r['outcome']} · L={length} ô · {r['ms']:.3f} ms")
        label(root,left,350+offset,f"S {tuple(case['start'])}    G {tuple(case['goal'])}")
    if case["oracle_route"]:
        label(root,18,height-7,"Nét đứt tím: đường tham chiếu V")
    ET.ElementTree(root).write(file,encoding="utf-8",xml_declaration=True)


def chart(file,title,panels):
    """One independently scaled column per metric; explicit units and missing markers."""
    height=85+24*max(len(items) for _,items in panels)
    width=430
    columns=min(2,len(panels))
    root=canvas(width*columns,30+height*math.ceil(len(panels)/columns),title)
    for i,(unit,items) in enumerate(panels):
        left=(i%columns)*width+12
        top=(i//columns)*height+30
        vals=[v for _,_,v in items if v is not None]
        low=min([0,*vals])
        high=max([0,*vals])
        use_log="ms" in unit and vals and min(vals)>0 and max(vals)>30*min(vals)
        if use_log:
            low,high=math.floor(math.log10(min(vals))),math.ceil(math.log10(max(vals)))
        if low==high:
            high=low+1
        label(root,left,top+23,unit+(" · log10" if use_log else " · tuyến tính"))
        for j,(name,a,v) in enumerate(items):
            y=top+48+24*j
            label(root,left,y,name,font_size=12)
            x=left+163
            child(root,"line",x1=x,x2=x+167,y1=y-4,y2=y-4,stroke="#a8b5c1")
            if v is not None:
                pos=(math.log10(v) if use_log else v)-low
                child(root,"circle",cx=x+167*pos/(high-low),cy=y-4,r=4,fill=COLORS[a])
            label(root,x+184,y,"N/A" if v is None else f"{v:.3f}")
        for frac in (0,.5,1):
            tick=low+frac*(high-low)
            label(root,left+163+167*frac,top+height-13,f"{(10**tick if use_log else tick):.2g}",text_anchor="middle")
    ET.ElementTree(root).write(file,encoding="utf-8",xml_declaration=True)


ALGORITHMS = ("astar", "theta_star", "aco")
ASTAR_SETTINGS = {"open_list": "heap"}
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


def aco_settings(solver):
    return {name: getattr(solver, name) for name in
            ("ants", "rounds", "seed", "alpha", "beta", "rho", "q", "elite_weight")}


def attempt(case, parser, a, parameters, seed):
    grid,s,t = parser.get_input(case["index"])
    before = [row.copy() for row in grid]
    settings = {}
    if a=="aco":
        solver = ACOSolver(seed=seed,**parameters)
        settings = aco_settings(solver)
        solve = solver.solve
    elif a=="astar":
        settings = ASTAR_SETTINGS
        solve = partial(astar.solve, **settings)
    else:
        solve = theta_star.solve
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
        if "astar" in algorithms and any(json.loads(s) != ASTAR_SETTINGS for (s,) in
                db.execute("SELECT DISTINCT settings FROM attempts WHERE algorithm='astar'")):
            raise ValueError("Existing A* measurements use another OPEN implementation. Use a new --output-dir.")
        done = {tuple(row[:4]): row[4:] for row in db.execute(
            "SELECT case_id,algorithm,config,rep,seed,settings,error FROM attempts")}
        previous = None
        new = skipped = 0
        for case, a, cfg, rep, seed, parameters in jobs:
            key = (case["case_id"], a, cfg, rep)
            if key in done:
                old_seed, settings, error = done[key]
                expected = aco_settings(ACOSolver(seed=seed, **parameters)) if a=="aco" else {}
                if a=="astar":
                    expected = ASTAR_SETTINGS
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


TITLES = {
    1: "Đường thẳng trên bản đồ mở",
    2: "Theta* bỏ lỡ đường nhìn trực tiếp",
    3: "Khoảng cách đến tối ưu any-angle",
    4: "Hành lang hẹp",
    5: "Thời gian tìm đường giữa các vách chắn",
    8: "Tăng số vòng lặp trên Clutter",
    9: "Nhánh rẽ và đường vòng",
    10: "Chọn nghiệm tốt nhất trong 30 seed",
    11: "Ảnh hưởng của số kiến",
    12: "Kích thước và mật độ vật cản"
}
PURPOSE = {
    1: "So đường qua tâm ô nhìn thấy nhau với đường tối ưu 8 hướng.",
    2: "Kiểm tra liệu Theta* có chọn đoạn thẳng ngắn nhất khi đích nhìn thấy được.",
    3: "Đo sai khác với đường tối ưu trên đồ thị các tâm ô nhìn thấy nhau.",
    4: "Kiểm tra liệu nối các waypoint có làm ngắn đường trong hành lang.",
    5: "So thời gian của hai heuristic khi đường đi phải tránh nhiều vách chắn.",
    8: "Giữ nguyên 30 seed, so sánh 15 và 50 vòng cho mỗi lần solve.",
    9: "Đo độ dài và tỷ lệ thành công trên đường có nhánh rẽ.",
    10: "So nghiệm ACO tốt nhất với trung bình 30 seed và hai heuristic.",
    11: "Giữ nguyên 15 vòng, so 12, 24 và 48 kiến.",
    12: "So hai cỡ lưới và ba mức mật độ trên hai layout mỗi tổ hợp."
}
CONFIGS = {8:["rounds50"], 11:["ants24","ants48"]}
METRICS = {"length":"Độ dài TB (ô)", "best":"Tốt nhất (ô)", "success":"Thành công (%)",
           "ms":"Thời gian TB (ms)", "total_s":"Tổng thời gian (s)", "gap":"Gap tới oracle (%)",
           "sd":"SD độ dài (ô)", "relative":"So với A* (%)"}


def load_run(output, dataset):
    cases = {c["case_id"]:c for c in records(dataset)}
    expected = {(c["case_id"],a,cfg,rep,seed):params
                for c,a,cfg,rep,seed,params in schedule(dataset,cases.values())}
    file = (output/dataset/"ledger.sqlite").resolve()
    with closing(sqlite3.connect(f"{file.as_uri()}?mode=ro",uri=True)) as db:
        db.row_factory = sqlite3.Row
        modes = [json.loads(s) for (s,) in db.execute(
            "SELECT DISTINCT settings FROM attempts WHERE algorithm='astar'")]
        if len(modes)!=1 or modes[0] not in ({}, ASTAR_SETTINGS):
            raise ValueError(f"{dataset}: missing, mixed or unknown A* OPEN settings")
        rows = []
        examples = {}
        for row in db.execute("SELECT * FROM attempts ORDER BY case_id,algorithm,config,rep"):
            r = dict(row)
            cid,a,cfg,rep,seed = (r[k] for k in ("case_id","algorithm","config","rep","seed"))
            key = cid,a,cfg,rep,seed
            if key not in expected or r["error"]:
                raise ValueError(f"Unexpected attempt: {key}")
            overrides = expected.pop(key)
            settings = aco_settings(ACOSolver(seed=seed, **overrides)) if a=="aco" else {}
            if a=="astar":
                settings = modes[0]
            if json.loads(r["settings"]) != settings:
                raise ValueError(f"Configuration differs from measured run: {key}")
            path = r.pop("route")
            if dataset=="custom" and cases[cid]["representative_for"]:
                if rep==1:
                    examples[cid,a,cfg] = dict(r,path=json.loads(path or "null"))
                if a=="aco" and cfg=="default" and r["outcome"]=="found":
                    old = examples.get((cid,a,"best"))
                    if old is None or r["length"]<old["length"]:
                        examples[cid,a,"best"] = dict(r,path=json.loads(path),config="best-of-30")
            rows.append(r)
    if expected:
        raise ValueError(f"{dataset}: missing {len(expected)} attempts")
    backend = "BinaryMinHeap" if modes[0] else "heapq"
    return cases, group_cases(rows,cases), examples, Counter(r["outcome"] for r in rows), backend


def figure(name, title):
    return f"![{title}](figures/{name}.svg)"


def table(headers, rows):
    def cell(x):
        if x is None: return "N/A"
        return f"{x:.3f}" if isinstance(x,float) else str(x)
    def line(values):
        return "| " + " | ".join(map(cell,values)) + " |"
    return "\n".join([line(headers),line(["---"]*len(headers)),*(line(r) for r in rows)])


def display(folder, name, title, items, fields):
    chart(folder/(name+".svg"),title,[(METRICS[k],[(label,a,s[k]) for label,a,s in items]) for k in fields])
    return figure(name,title)


def case_text(i,c,base,extra):
    a,t,o = base
    g,v = c["G"],c["V"]
    if i==1:
        return f"Theta* đạt {t['length']:.2f} ô, bằng đoạn thẳng V. A* cần {g:.2f} ô vì hướng đi bị giới hạn. Trên bản đồ mở này, LOS giúp giảm độ dài."
    if i==2:
        return (f"Đoạn trực tiếp dài √85 = {v:.3f} ô; nét đứt tím nối hai đầu mút. "
                f"Theta* đi qua (24,13), tránh hai ô cản (23,14) và (22,16), dài {t['length']:.3f} ô. "
                f"Đường trả về hợp lệ nhưng dài hơn đoạn trực tiếp {t['gap']:.2f}%.")
    if i==3:
        return f"Đường tím đứt là nghiệm oracle dài {v:.3f} ô. Theta* dài {t['length']:.3f} ô, chênh {t['gap']:.2f}%. Basic Theta* có thể bỏ lỡ đường tối ưu qua tâm ô."
    if i==4:
        return f"A* và Theta* cùng đi {g:.1f} ô. Các đoạn nối dài nằm dọc hành lang nên tiết kiệm waypoint mà không tiết kiệm quãng đường. Lợi thế độ dài của Theta* phụ thuộc hình học."
    if i==5:
        return f"A* mất {a['ms']:.2f} ms mỗi lượt; Theta* mất {t['ms']:.2f} ms. Theta* đạt đường ngắn hơn trên map này. Phép đo toàn bộ solve cho thấy đánh đổi thời gian và độ dài; chi phí riêng của LOS chưa được đo."
    if i==8:
        s=extra[0]
        return f"Khi tăng lên 50 vòng, độ dài trung bình đổi từ {o['length']:.2f} thành {s['length']:.2f} ô. Tổng chi phí tăng từ {o['total_s']:.2f} lên {s['total_s']:.2f} giây. Hai cấu hình dùng cùng 30 seed."
    if i==9:
        return f"Trên record có nhánh rẽ, ACO đạt {o['valid']}/{o['n']} nghiệm, dài trung bình {o['length']:.2f} ô. Độ dài tối ưu trên lưới là {g:.2f} ô."
    if i==10:
        return f"Qua {o['n']} seed, ACO trung bình {o['length']:.3f} ô, tốt nhất {o['best']:.3f} ô. Mốc so sánh là G = {g:.3f} ô và Theta* ({t['length']:.3f} ô). Chi phí để chọn nghiệm đó là {o['total_s']:.2f} giây cho toàn bộ 30 seed."
    if i==11:
        return f"Độ dài trung bình đổi từ {o['length']:.2f} thành {extra[-1]['length']:.2f} ô khi tăng từ 12 lên 48 kiến. Tổng thời gian tăng từ {o['total_s']:.2f} lên {extra[-1]['total_s']:.2f} giây. Best-of-30 ở 24 và 48 kiến lần lượt là {extra[0]['best']:.2f} và {extra[1]['best']:.2f} ô; nhiều kiến hơn không bảo đảm best tốt hơn."
    return f"Ở layout minh họa, ACO giải được {o['valid']}/{o['n']} lượt. Biểu đồ gộp hai layout cho mỗi cỡ và mật độ, với tập vật cản lồng nhau từ 10% lên 30%. Khi mật độ thay đổi, độ dài đường khả thi cũng đổi; hai layout mỗi nhóm chưa đủ để suy ra một quy luật chung."


def targeted(folder, cases, stats, examples):
    doc=[]
    for i,title in TITLES.items():
        tc=f"TC{i:02}"
        selected=[c for c in cases.values() if tc in c["representative_for"]]
        if len(selected)!=1:
            raise ValueError(f"{tc} needs one representative")
        c=selected[0]
        cid=c["case_id"]
        grid=MovingAIParser(c["map"],c["scenario"]).get_input(c["index"])[0]
        base=[stats[cid,a,"default"] for a in ALGORITHMS]
        items=[(LABEL[a],a,s) for a,s in zip(ALGORITHMS,base)]
        samples=[examples[cid,a,"default"] for a in ALGORITHMS]
        extra=[stats[cid,"aco",k] for k in CONFIGS.get(i,[])]
        for cfg,s in zip(CONFIGS.get(i,[]),extra):
            items.append(("ACO "+cfg,"aco",s))
            samples.append(examples[cid,"aco",cfg])
        if i==10:
            samples.append(examples[cid,"aco","best"])
        name=tc+"-paths"
        route_figure(folder/(name+".svg"),c,grid,samples)
        doc.extend([f"### {tc} · {title}",PURPOSE[i],
                    f"`{cid}` · {c['width']}×{c['height']} · {c['start']} → {c['goal']} · cản {100*c['density']:.1f}%.",
                    figure(name,"Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình")])
        if i==2:
            route_figure(folder/"TC02-zoom.svg",c,grid,[examples[cid,"theta_star","default"]],zoom=True)
            doc.append(figure("TC02-zoom","LOS trực tiếp, hai ô cản và waypoint của Theta*"))
        fields={2:["length","gap"],3:["length","gap"],5:["ms","length"],
                8:["length","sd","total_s"],9:["length","ms"],
                10:["best","length","total_s"],11:["best","length","total_s"]}.get(i,["length","ms"])
        doc.append(table(["Cấu hình","Hợp lệ/lượt",*(METRICS[k] for k in fields)],
                         [(label,f"{s['valid']}/{s['n']}",*(s[k] for k in fields)) for label,a,s in items]))
        chart_items=items
        if i==12:
            chart_items=[]
            for size in (32,64):
                for pct in (10,20,30):
                    ids=[cid for cid,c in cases.items() if c["family"]=="density" and c["width"]==size and round(100*c["density"])==pct]
                    group=comparison(stats,ids,ALGORITHMS)
                    chart_items.extend((f"{size}×{size} · {pct}% · {LABEL[a]}",a,group[a]) for a in ALGORITHMS)
            fields=["length","ms","success"]
        doc.append(display(folder,tc+"-metrics",title,chart_items,fields))
        sentences=case_text(i,c,base,extra).rsplit(". ",1)
        doc.append(". ".join(sentences[:-1])+". **Kết luận.** "+sentences[-1])
    return doc


def generate(output):
    folder=output/"figures"
    folder.mkdir(parents=True,exist_ok=True)
    custom,cs,examples,cc,custom_open=load_run(output,"custom")
    moving,ms,_,mc,moving_open=load_run(output,"movingai")
    doc=["# So sánh A*, Basic Theta* và ACO", "## 1. Tổng quan",
         "ACO dùng phiên bản của Thiên tại `origin/feat/aco@1d36106`. Các số đo ACO được chạy lại. A* và Theta* dùng các lượt đã lưu. TC06 và TC07 được bỏ do solver mới đã bỏ giới hạn bước; toàn bộ record hành lang vẫn thuộc tập Custom.",
         f"Cấu trúc OPEN của A* trong các lượt đã đo: Custom dùng `{custom_open}`, MovingAI dùng `{moving_open}`.",
         f"Đo trên {len(custom)} ca Custom ({sum(cc.values())} lượt, gồm sweep) và {len(moving)} record MovingAI "
         f"({sum(mc.values())} lượt). Custom có {cc['none']} lần trả None; MovingAI có {mc['found']} đường hợp lệ.",
         "Mỗi ca dùng một start và một goal trên lưới nhị phân, cấm cắt góc. A* (octile, weight 1) và ACO đi 8 hướng. "
         "Basic Theta* nối các tâm ô nhìn thấy nhau. Đo trực tiếp solver gốc, giữ nguyên đường trả về; tổng độ dài Euclid tính sau khi kiểm định.",
         "Custom dùng 5 lượt cho mỗi heuristic và 30 seed ghép cho ACO (12 kiến, 15 vòng, α=1, β=32, ρ=0,2, q=10, elite_weight=0). "
         "MovingAI dùng một lượt/thuật toán, ACO seed 0. Thời gian trung bình và tỷ lệ thành công tính trên mọi lượt; "
         "độ dài, best và SD mẫu chỉ dùng đường hợp lệ. Gap dùng tối ưu lưới G cho A*/ACO, tối ưu qua tâm ô V cho Theta* khi có oracle.",
         "## 2. Mười ca tĩnh đại diện",*targeted(folder,custom,cs,examples)]
    groups={}
    overview=[]
    for ds,stats,cases,families in (("Custom",cs,custom,["Custom"]),("MovingAI",ms,moving,["random","maze"])):
        items=[]
        for family in families:
            ids=[cid for cid,c in cases.items() if ds=="Custom" or c["family"]==family]
            group=comparison(stats,ids,ALGORITHMS)
            groups[family]=group
            for a,s in group.items():
                overview.append(dict(dataset=ds,family=family,algorithm=a,**s))
                items.append((family+" · "+LABEL[a],a,s))
        doc.extend(["## "+("3. Toàn bộ Custom" if ds=="Custom" else "4. Full MovingAI"),
                    "Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.",
                    table(["Nhóm / solver","Ca ghép/tổng","Hợp lệ/lượt","TB ô","TB ms","So A* (%)"],
                          [(label,f"{s['matched']}/{s['cases']}",f"{s['valid']}/{s['n']}",s["length"],s["ms"],s["relative"]) for label,a,s in items]),
                    display(folder,"overall_"+ds.lower()+"_algorithms","So sánh "+ds,items,["length","relative","ms","success"])])
        if ds=="Custom":
            s=groups["Custom"]["aco"]
            doc.append(f"ACO có nghiệm trên {s['matched']}/{s['cases']} ca ghép. Tỷ lệ thành công mặc định {s['success']:.2f}%.")
        else:
            doc.append("Cả ba giải đủ Random và Maze. A* nhanh nhất trung bình ở cả hai họ; Theta* cho đường ngắn nhất trung bình.")
    items=[(family+" · "+("Meta · " if a=="aco" else "Heur · ")+LABEL[a],a,g[a])
           for family,g in groups.items() for a in ALGORITHMS]
    doc.extend(["## 5. Heuristic và metaheuristic",
                display(folder,"heuristic_vs_metaheuristic","Hai heuristic và một metaheuristic trên cùng các record",items,["relative","ms","success"]),
                table(["Phương pháp","Bằng chứng","Đánh đổi"],[
                ["A* · heuristic","Đạt G; TC04 cùng độ dài với Theta*.","Nhanh trên Random và Maze; chỉ dùng cạnh lưới."],
                ["Basic Theta* · heuristic","TC01 đạt đoạn thẳng; TC02–03 còn gap so với V.","Đường ngắn hơn trung bình trên MovingAI; thời gian trung bình lớn hơn A*."],
                ["ACO · metaheuristic","TC08 đo hiệu ứng tăng số vòng trên cùng 30 seed.","Phụ thuộc seed và ngân sách. TC10 cho thấy chi phí của việc chọn nghiệm tốt nhất."]]),
                "Hai heuristic cho kết quả xác định trên cùng ca. Phân tán độ dài của ACO trong TC08 và chênh lệch giữa best và mean trong TC10 phản ánh biến động giữa seed. Chi phí chọn nghiệm là tổng thời gian của mọi seed.",
                "## 6. Kết luận",
                "Trên các phép đo này, A* phù hợp khi cần tối ưu lưới và thời gian thấp. Theta* tận dụng LOS để giảm quãng đường, với chi phí thời gian và khả năng bỏ lỡ đường tốt hơn. TC08 và TC11 đo mức thay đổi độ dài khi tăng số vòng và số kiến; kết quả không cho thấy lợi thế độ dài so với hai heuristic trên hai bản đồ MovingAI.",
                "## 7. Giới hạn",
                "ACO dùng cùng đồ thị với A* tối ưu nên không thể ngắn hơn G. Basic Theta* không bảo đảm tối ưu any-angle; V chỉ được chứng nhận ở một số ca và chỉ cho waypoint tại tâm ô. Custom được chọn có chủ đích. MovingAI có hai raster 32×32, ACO chỉ một seed/record. Thời gian phụ thuộc máy và thứ tự đo. Bài toán chỉ có một cặp đầu cuối.",
                "[Hướng dẫn và nguồn dữ liệu](../README.md) · [Bảng tổng hợp](comparison.csv)"])
    tc13_report = Path("dynamic/representative/benchmark_report.md")
    if (output / tc13_report).is_file():
        doc.extend(["## TC13 · Tìm đường trong môi trường động",
                    "Đổi vật cản hoặc đích giữa các lần lập kế hoạch. Các bảng TC13 so sánh cả Adaptive ACO.",
                    f"[Kết quả trên Random và Maze]({tc13_report.as_posix()})"])
    with (output/"comparison.csv").open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(overview[0]))
        writer.writeheader()
        writer.writerows(overview)
    (output/"report_benchmark.md").write_text("\n\n".join(doc)+"\n",encoding="utf-8")


SCENARIOS = CASES / 'dynamic_scenarios.json'
ALGOS = ("astar","theta_star","aco","adaptive")
PARAMS = dict(ants=4,rounds=8,alpha=1,beta=2,rho=.2,q=10.)
TC13_SEEDS = (0, 1, 2)


class Environment:
    def __init__(self, grid, start, goal):
        validate_input(grid,start,goal)
        self.grid = [row.copy() for row in grid]
        self.position, self.goal = start, goal
        self.version = 0
        self.travel = 0.0
        self.collisions = 0

    def snapshot(self):
        return [row.copy() for row in self.grid]

    def apply(self, event):
        grid = self.snapshot()
        seen = set()
        for key, target in (("remove",0), ("add",1)):
            for point in event.get(key, []):
                x,y = point
                if not (0 <= y < len(grid) and 0 <= x < len(grid[0])):
                    raise ValueError("Event outside map")
                if (x,y) in seen or grid[y][x] == target:
                    raise ValueError("Contradictory or redundant obstacle change")
                seen.add((x,y))
                grid[y][x] = target
        goal = tuple(event.get("goal",self.goal))
        if not seen and goal == self.goal:
            raise ValueError("Empty event")
        validate_input(grid,self.position,goal)
        self.grid, self.goal = grid, goal
        self.version += 1

    def advance(self, path, model):
        """Execute exactly one legal subsegment to the next collinear cell center."""
        a,b = path[:2]
        dx,dy = b[0]-a[0],b[1]-a[1]
        steps = gcd(abs(dx),abs(dy))
        if a != self.position or steps == 0:
            raise ValueError("Invalid movement start or segment")
        stop = a[0]+dx//steps, a[1]+dy//steps
        check = validate_path(self.grid,a,stop,[a,stop],algorithm=model)
        if not check.is_valid:
            raise ValueError(check.errors)
        self.travel += dist(a,stop)
        self.position = stop
        # Audit the committed segment separately from the pre-movement guard.
        if not validate_path(self.grid,a,self.position,[a,self.position],algorithm=model).is_valid:
            self.collisions += 1
        return path[1:] if stop==b else [stop,*path[1:]]


def respond(env, previous, solver, model, policy, event=None, position=None, clock=perf_counter_ns):
    """Nanosecond boundaries include snapshot and dispatch costs in the outer timer."""
    begin = clock()
    if position is not None:
        env.position = position
        if previous and position in previous:
            previous = previous[previous.index(position):]
    if event:
        try:
            env.apply(event)
        except ValueError as exc:
            elapsed = (clock()-begin)/1e6
            return None, dict(status="rejected",error=str(exc),called=False,reused=False,
                              update_ms=elapsed,remaining_ms=0.,solve_ms=0.,validation_ms=0.,
                              response_ms=elapsed,length=None)
    grid = env.snapshot()
    updated = clock()
    remaining = validate_path(grid,env.position,env.goal,previous,algorithm=model) if event else None
    checked = clock()
    reuse = bool(remaining and remaining.is_valid and policy=="reuse")
    path = previous
    error = ""
    if not reuse:
        try:
            path = solver(grid,env.position,env.goal)
        except Exception as exc:
            path, error = None, repr(exc)
    solved = clock()
    if reuse:
        # Length is a reporting metric; validation already ran above.
        result = remaining
        status = "valid"
    else:
        result = validate_path(env.grid,env.position,env.goal,path,algorithm=model)
        status = "error" if error else result.status
        if result.errors:
            error = "; ".join(result.errors)
    end = clock()
    return path if status=="valid" else None, dict(status=status,error=error,called=not reuse,reused=reuse,
        update_ms=(updated-begin)/1e6,remaining_ms=((end if reuse else checked)-updated)/1e6,
        solve_ms=0. if reuse else (solved-checked)/1e6,validation_ms=0. if reuse else (end-solved)/1e6,
        response_ms=(end-begin)/1e6,length=result.path_length)


def scenario(family, spec, case):
    stem = {"random":"random-32-32-20","maze":"maze-32-32-2"}[family]
    folder = ROOT/"data/movingai"/family
    grid = MovingAIParser(folder/"map"/(stem+".map"),folder/"scenarios"/(stem+"-random-1.scen")).get_input(0)[0]
    start, goal = tuple(spec["start"]),tuple(spec["goal"])
    for x,y in spec["initial_blocks"].get(case,[]):
        grid[y][x]=1
    gx,gy = goal
    ring = [(x,y) for x in range(gx-1,gx+2) for y in range(gy-1,gy+2)
            if (x,y)!=goal and grid[y][x]==0]
    events = []
    for item in spec["cases"][case]:
        event = dict(item)
        if "ring" in event:
            action = "add" if event.pop("ring")=="close" else "remove"
            event[action]=ring
        events.append(event)
    return Environment(grid,start,goal),events


def variants(algorithm,protocol,case):
    yield "equal",8,.5
    if protocol=="A" and algorithm in ("aco","adaptive"):
        for rounds in (4,2):
            yield "reduced",rounds,.5
        if algorithm=="adaptive" and case in ("D05","D06"):
            for retention in (0.,1.):
                yield "retention",8,retention


def create_solver(a,seed,retention):
    if a=="astar":
        return None,partial(astar.solve,open_list="heap")
    if a=="theta_star":
        return None,theta_star.solve
    colony = (AdaptiveACOSolver(goal_retention=retention,seed=seed,**PARAMS)
              if a=="adaptive" else ACOSolver(seed=seed,**PARAMS))
    return colony,colony.solve


def episode(spec, family, case, protocol, policy, a, seed, variant, rounds, retention, evidence):
    env,events = scenario(family,spec,case)
    colony,solve = create_solver(a,seed,retention)
    model = "aco" if colony else a
    identity=dict(family=family,case=case,protocol=protocol,policy=policy,algorithm=a,seed=seed,
                  variant=variant,rounds=rounds if colony else None,retention=retention if a=="adaptive" else None)
    rows=[]
    path=None
    termination="complete_replay"
    for index,event in enumerate([None,*events]):
        if protocol=="B" and event:
            while env.travel < event["distance"] and path and len(path)>1:
                path=env.advance(path,model)
            if env.travel < event["distance"]:
                termination="arrived_early" if env.position==env.goal else "stalled"
                break
        if index and colony:
            colony.rounds=rounds
        capture=(family=="random" and protocol=="A" and a=="adaptive" and seed==0 and
                 variant=="equal" and index==1 and case in ("D02","D05"))
        if capture:
            prior=dict(grid=env.snapshot(),goal=env.goal,path=path,start=env.position)
            before=colony.bonus.copy()
        position=tuple(event["position"]) if event and protocol=="A" else None
        path,metrics=respond(env,path,solve,model,policy,event,position)
        # Independent references and diagnostics are outside response timing.
        distances,_=grid_references(grid_graph(env.grid),env.position)
        optimal=distances.get(env.goal)
        baseline=calculate_path_length(astar.solve(env.grid,env.position,env.goal,open_list="heap"))
        length=metrics["length"]
        row=dict(**identity,index=index,version=env.version,start=env.position,goal=env.goal,
                 threshold=event["distance"] if event else None,travel=env.travel if protocol=="B" else None,
                 **metrics,grid_optimal=optimal,astar_length=baseline,
                 relative_pct=100*(length/baseline-1) if length is not None and baseline else None,
                 gap_pct=100*(length/optimal-1) if length is not None and optimal and a!="theta_star" else None,
                 retained=colony.retained if a=="adaptive" and metrics["called"] else None,
                 invalidated=colony.invalidated if a=="adaptive" and metrics["called"] else None,
                 failure=("unreachable" if optimal is None else "unsolved")
                         if metrics["status"]=="none" else metrics["error"])
        rows.append(row)
        if capture:
            # Replay only preparation on a detached copy for the actual pre-search edge weights.
            probe=AdaptiveACOSolver(goal_retention=retention)
            probe.shape=(len(env.grid),len(env.grid[0]))
            probe.previous_goal=prior["goal"]
            probe.bonus=before.copy()
            probe._prepare(env.grid,env.goal)
            assert (probe.retained,probe.invalidated)==(colony.retained,colony.invalidated)
            evidence[case]=dict(prior=prior,grid=env.snapshot(),start=env.position,goal=env.goal,path=path,
                                event=event,before=before,prepared=probe.bonus)
        if metrics["status"] in ("invalid","rejected","error"):
            termination=metrics["status"]
            break
    if protocol=="B" and termination=="complete_replay":
        while path and len(path)>1:
            path=env.advance(path,model)
        termination="arrived" if env.position==env.goal else "stalled"
    calls=[r for r in rows[1:] if r["called"]]
    summary=dict(**identity,scheduled=len(events),processed=len(rows)-1,
                 pending=len(events)-len(rows)+1,termination=termination,
                 completed=env.position==env.goal if protocol=="B" else None,
                 travel=env.travel if protocol=="B" else None,collisions=env.collisions if protocol=="B" else None,
                 initial_ms=rows[0]["solve_ms"],planning_ms=sum(r["solve_ms"] for r in rows),
                 replans=len(calls),valid_replans=sum(r["status"]=="valid" for r in calls),
                 reused=sum(r["reused"] for r in rows),event_ms=sum(r["response_ms"] for r in rows[1:]))
    return summary,rows


def export(file,rows):
    with file.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


DYNAMIC_COLORS={"astar":"#245da8","theta_star":"#08796f","aco":"#ab580e","adaptive":"#92347b"}
NAMES={"astar":"A*","theta_star":"Theta*","aco":"Standard ACO","adaptive":"Adaptive ACO"}


def groups(rows,fields):
    grouped=defaultdict(list)
    for r in rows:
        grouped[tuple(r[f] for f in fields)].append(r)
    return grouped


def avg(values):
    seq=list(values)
    return st.fmean(seq) if seq else None


def fmt(v):
    return "—" if v is None else f"{v:.3f}" if isinstance(v,float) else str(v)


def distribution(values):
    xs=sorted(values)
    if not xs:
        return dict(n=0,mean=None,median=None,sd=None,p90=None,total=None)
    rank=.9*(len(xs)-1)
    p90=xs[int(rank)]+(rank%1)*(xs[math.ceil(rank)]-xs[int(rank)])
    return dict(n=len(xs),mean=avg(xs),median=st.median(xs),sd=st.stdev(xs) if len(xs)>1 else None,
                p90=p90,total=sum(xs))


def dynamic_table(headers,rows):
    def line(row):
        return "| "+" | ".join(fmt(v) for v in row)+" |"
    return "\n".join([line(headers),line(["---"]*len(headers)),*(line(r) for r in rows)])


def svg(w,h,title):
    root=Element("svg",xmlns="http://www.w3.org/2000/svg",viewBox=f"0 0 {w} {h}",
                 attrib={"font-family":"sans-serif","font-size":"13"})
    node(root,"rect",width=w,height=h,fill="white")
    dynamic_label(root,14,25,title)
    return root


def node(root,tag,**attrs):
    return SubElement(root,tag,{k.replace("_","-"):str(v) for k,v in attrs.items()})


def dynamic_label(root,x,y,text,**attrs):
    node(root,"text",x=x,y=y,**attrs).text=str(text)


def save(root,path):
    ElementTree(root).write(path,encoding="utf-8",xml_declaration=True)


def maps(out,case,e,pheromone=False):
    root=svg(740,405,case+(" · bonus trước / sau lọc, trước khi kiến mới chạy" if pheromone else " · kế hoạch trước và sau sự kiện"))
    payload=dict(family="random",case=case,seed=0,algorithm="adaptive",protocol="A",
                 prior=e["prior"],grid=e["grid"],start=e["start"],goal=e["goal"],path=e["path"],event=e["event"])
    if pheromone:
        for field in ("before","prepared"):
            payload[field]=[[a,b,weight] for (a,b),weight in e[field].items()]
    node(root,"metadata").text=json.dumps(payload,separators=(",",":"))
    for i,frame in enumerate((e["prior"],e)):
        left=18+i*365
        scale=9
        def xy(p):
            return left+(p[0]+.5)*scale,65+(p[1]+.5)*scale
        dynamic_label(root,left,51,("Trước" if not i else "Sau")+f" · S {frame['start']} · G {frame['goal']}")
        node(root,"rect",x=left,y=65,width=288,height=288,fill="#eaf0f2")
        for y,row in enumerate(frame["grid"]):
            for x,blocked in enumerate(row):
                if blocked:
                    node(root,"rect",x=left+x*scale,y=65+y*scale,width=scale,height=scale,fill="#4a5663")
        if pheromone:
            edges=e["prepared"] if i else e["before"]
            largest=max(e["before"].values(),default=1)
            for (a,b),weight in edges.items():
                x,y=xy(a); u,v=xy(b)
                color="#008064" if (a,b) in e["prepared"] else "#cf263d"
                node(root,"line",x1=x,y1=y,x2=u,y2=v,stroke=color,stroke_width=1+2*weight/largest)
        elif frame["path"]:
            node(root,"polyline",points=" ".join(f"{x},{y}" for x,y in map(xy,frame["path"])),
                 fill="none",stroke=DYNAMIC_COLORS["adaptive"],stroke_width=2)
        if i:
            for p in e["event"].get("add",[]):
                x,y=xy(p)
                node(root,"rect",x=x-4,y=y-4,width=8,height=8,fill="#dd3247")
        for p,color in ((frame["start"],"#166b2e"),(frame["goal"],"#db8000")):
            x,y=xy(p);node(root,"circle",cx=x,cy=y,r=3.8,fill=color,stroke="black")
    dynamic_label(root,16,379,"Xanh lá: robot · Cam: goal · Đỏ: vật cản mới" if not pheromone else
          f"Xanh: giữ {len(e['prepared'])} cạnh · Đỏ: loại {len(e['before'])-len(e['prepared'])} cạnh · độ dày theo bonus")
    name="08-pheromone" if pheromone else ("01-obstacle" if case=="D02" else "02-goal")
    save(root,out/(name+".svg"))
    return name


def bars(out,name,title,rows,log=False):
    root=svg(760,78+28*len(rows),title)
    vals=[math.log10(1+v) if log else v for _,_,v in rows]
    maximum=max([1e-12,*vals])
    for i,((s,a,v),val) in enumerate(zip(rows,vals)):
        y=60+28*i
        dynamic_label(root,15,y,s)
        node(root,"rect",x=240,y=y-10,width=390*val/maximum,height=10,fill=DYNAMIC_COLORS[a])
        dynamic_label(root,640,y,fmt(v))
    save(root,out/(name+".svg"))
    return name


def marker(root,a,x,y):
    color=DYNAMIC_COLORS[a]
    if a=="astar":
        node(root,"rect",x=x-4,y=y-4,width=8,height=8,fill=color)
    elif a=="theta_star":
        node(root,"polygon",points=f"{x},{y-6} {x+5},{y+4} {x-5},{y+4}",fill=color)
    elif a=="aco":
        node(root,"circle",cx=x,cy=y,r=4,fill=color)
    else:
        node(root,"polygon",points=f"{x-5},{y} {x},{y-5} {x+5},{y} {x},{y+5}",fill=color)


def scatter(out,points):
    root=svg(880,385,"Thời gian – chất lượng · cùng giao snapshot hợp lệ")
    xs=[math.log10(max(t,.000001)) for _,_,t,_ in points]
    ys=[q for _,_,_,q in points]
    if not xs:
        dynamic_label(root,25,90,"Không có giao snapshot hợp lệ")
    else:
        lo,hi=min(xs)-.2,max(xs)+.2
        bottom,top=min(ys)-.5,max(ys)+.5
        for i in range(5):
            x=60+100*i; y=300-55*i
            dynamic_label(root,x-12,320,f"{10**(lo+(hi-lo)*i/4):.2g}")
            dynamic_label(root,8,y+4,f"{bottom+(top-bottom)*i/4:.1f}")
            node(root,"line",x1=55,x2=465,y1=y,y2=y,stroke="#d3dce0")
        dynamic_label(root,15,55,"Độ dài còn lại (ô)")
        dynamic_label(root,110,355,"Thời gian solve TB (ms, log10)")
        for i,((name,a,ms,q),value) in enumerate(zip(points,xs)):
            x=60+400*(value-lo)/(hi-lo);y=300-220*(q-bottom)/(top-bottom)
            marker(root,a,x,y)
            marker(root,a,490,64+24*i)
            dynamic_label(root,504,69+24*i,f"{name}: {ms:.3f} ms / {q:.2f} ô")
    save(root,out/"06-tradeoff.svg")


def cumulative(out,base):
    root=svg(690,335,"D04 · thời gian phản hồi tích lũy trung bình, gồm cả thất bại")
    by=groups([r for r in base if r["case"]=="D04"],["algorithm","index"])
    curves={}
    for a in DYNAMIC_COLORS:
        total=0.
        curve=[0.]
        for i in (1,2,3):
            if (a,i) not in by: break
            total+=avg(r["response_ms"] for r in by[a,i])
            curve.append(total)
        if len(curve)>1: curves[a]=curve
    maximum=max([1,*[max(v) for v in curves.values()]])
    for i in range(4):
        dynamic_label(root,52+120*i,285,i)
    dynamic_label(root,120,311,"Chỉ số sự kiện")
    for i in range(5):
        dynamic_label(root,4,264-45*i,f"{maximum*i/4:.1f}")
        node(root,"line",x1=52,x2=422,y1=260-45*i,y2=260-45*i,stroke="#d7dfe4")
    dynamic_label(root,12,55,"ms")
    for i,(a,curve) in enumerate(curves.items()):
        pts=[(52+120*j,260-180*v/maximum) for j,v in enumerate(curve)]
        node(root,"polyline",points=" ".join(f"{x},{y}" for x,y in pts),fill="none",stroke=DYNAMIC_COLORS[a])
        for x,y in pts: marker(root,a,x,y)
        dynamic_label(root,445,82+32*i,f"{NAMES[a]}: {curve[-1]:.3f} ms",fill=DYNAMIC_COLORS[a])
    save(root,out/"04-cumulative.svg")


def matched(rows):
    by=groups(rows,["algorithm","rounds"])
    sets=[{(r["family"],r["case"],r["index"],r["seed"]) for r in rs if r["status"]=="valid"} for rs in by.values()]
    common=set.intersection(*sets) if sets else set()
    points=[]
    for (a,rounds),sample in by.items():
        paired=[r for r in sample if (r["family"],r["case"],r["index"],r["seed"]) in common]
        if paired:
            points.append((NAMES[a]+(f" R{rounds}" if rounds else ""),a,
                           avg(r["solve_ms"] for r in paired),avg(r["length"] for r in paired)))
    return common,points


def report(out,episodes,rows,evidence):
    figs=out/"figures";figs.mkdir(exist_ok=True)
    docs=["# TC13 · Đường đi động · "+out.name,
          f"{len(episodes)} episode; {len(rows)} lần xác nhận kế hoạch gồm cả lần đầu. "
          "Thời gian tính bằng ms. Xem README về lịch sự kiện, baseline, oracle và giới hạn.",
          "## A · Replay cùng grid, vị trí và goal",
          "Mọi sự kiện đều gọi solver. Thống kê phản hồi thành công tách khỏi thời gian tới thất bại."]
    events=[r for r in rows if r["index"]]
    base=[r for r in events if r["protocol"]=="A" and r["variant"]=="equal"]
    fields=["protocol","policy","algorithm","variant","rounds","retention"]
    summaries=[]
    for key,sample in groups(events,fields).items():
        valid=[r for r in sample if r["status"]=="valid"]
        failed=[r for r in sample if r["status"]!="valid"]
        calls=[r for r in sample if r["called"]]
        eps=[e for e in episodes if tuple(e[k] for k in fields)==key]
        success_calls=sum(r["status"]=="valid" for r in calls)
        s=dict(zip(fields,key),events=len(sample),replans=len(calls),success_calls=success_calls,
               replan_success_pct=100*success_calls/len(calls) if calls else None,
               valid_events=len(valid),reuse_pct=100*sum(r["reused"] for r in sample)/len(sample),
               mean_replan_ms=avg(r["solve_ms"] for r in calls),mean_initial_ms=avg(e["initial_ms"] for e in eps),
               total_planning_ms=sum(e["planning_ms"] for e in eps),
               completion_pct=100*sum(bool(e["completed"]) for e in eps)/len(eps) if key[0]=="B" else None,
               total_event_ms=sum(r["response_ms"] for r in sample))
        for tag,part in (("success",valid),("failure",failed)):
            s.update({tag+"_"+k:v for k,v in distribution([r["response_ms"] for r in part]).items()})
        summaries.append(s)
    if summaries:
        with (out/"summary.csv").open("w",encoding="utf-8",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=summaries[0]);writer.writeheader();writer.writerows(summaries)
    docs.append(dynamic_table(["Solver","N hợp lệ / sự kiện","Mean","Median","SD mẫu","p90","Σ thành công","N lỗi","TB tới lỗi","TB solve mọi lần"],
               [(NAMES[s["algorithm"]],f"{s['valid_events']}/{s['events']}",*(s["success_"+k] for k in ("mean","median","sd","p90","total")),
                 s["failure_n"],s["failure_mean"],s["mean_replan_ms"]) for s in summaries if s["protocol"]=="A" and s["variant"]=="equal"]))
    names=[]
    for case,e in evidence.items():
        names.append(maps(figs,case,e))
        if case=="D02": names.append(maps(figs,case,e,True))
    if base:
        names.append(bars(figs,"03-response","Replay theo sự kiện · TB thành công (ms), độ dài thanh log10(1+ms)",
                     [(case+" · "+NAMES[a],a,v) for (case,a),rs in sorted(groups(base,["case","algorithm"]).items())
                      if (v:=avg(r["response_ms"] for r in rs if r["status"]=="valid")) is not None],True))
        if any(r["case"]=="D04" for r in base):
            cumulative(figs,base);names.append("04-cumulative")
        common,points=matched(base)
        names.append(bars(figs,"05-quality",f"Độ dài còn lại TB (ô) · {len(common)} snapshot-seed ghép",
                          [(name,a,q) for name,a,t,q in points]))
        budget=[r for r in events if r["protocol"]=="A" and r["variant"]!="retention"]
        common,points=matched(budget)
        scatter(figs,points);names.append("06-tradeoff")
        docs.extend(["### Ngân sách tái lập kế hoạch · lần đầu luôn 8 vòng",
                     f"Thời gian và độ dài dưới đây cùng dùng {len(common)} snapshot-seed hợp lệ chung. Cột thành công dùng toàn bộ lần thử của từng cấu hình.",
                     dynamic_table(["Cấu hình","TB solve ghép","TB ô ghép","Hợp lệ/lượt"],[(name,t,q,
                         f"{sum(r['status']=='valid' for r in rs)}/{len(rs)}") for name,a,t,q in points
                         for rs in [[r for r in budget if r['algorithm']==a and (r['rounds'] is None or name.endswith(' R'+str(r['rounds'])))]]])])
        paired=groups([r for r in base if r["algorithm"] in ("aco","adaptive")],["family","case","index","seed"])
        diffs=defaultdict(list)
        for (_,case,_,_),rs in paired.items():
            vals={r["algorithm"]:r["length"] for r in rs if r["status"]=="valid"}
            if len(vals)==2: diffs[case].append(vals["adaptive"]-vals["aco"])
        docs.extend(["### Kế thừa ở cùng ngân sách",
                     dynamic_table(["Ca","Cặp hợp lệ","Adaptive ngắn hơn","Bằng","Dài hơn","TB Δ ô"],[
                         (case,len(ds),sum(v < -1e-8 for v in ds),sum(abs(v)<=1e-8 for v in ds),sum(v>1e-8 for v in ds),avg(ds))
                         for case,ds in sorted(diffs.items())])])
        if diffs:
            differences=[delta for sample in diffs.values() for delta in sample]
            docs.append(f"Trên {len(differences)} cặp sự kiện có nghiệm ở cả hai bản ACO, kế thừa cho đường ngắn hơn ở "
                        f"{sum(d < -1e-8 for d in differences)} cặp và dài hơn ở {sum(d > 1e-8 for d in differences)} cặp. "
                        "Dấu của Δ là độ dài Adaptive trừ Standard. Các seed trên cùng bản đồ dùng chung hình học.")
        budget_results={name:(time,length) for name,_,time,length in points}
        if {"Standard ACO R8","Adaptive ACO R2"} <= budget_results.keys():
            t0,l0=budget_results["Standard ACO R8"]
            t1,l1=budget_results["Adaptive ACO R2"]
            docs.append(f"Khi chuyển từ Standard 8 vòng sang Adaptive 2 vòng, thời gian solve trung bình "
                        f"trên giao ca đổi từ {t0:.3f} sang {t1:.3f} ms và độ dài từ {l0:.3f} sang {l1:.3f} ô. "
                        "Hai hàng Standard/Adaptive cùng số vòng ở bảng ngân sách tách tác động của kế thừa khỏi tác động giảm tài nguyên.")
        sens=[r for r in events if r["protocol"]=="A" and r["algorithm"]=="adaptive" and r["case"] in ("D05","D06") and r["rounds"]==8]
        for (case,),rs in groups(sens,["case"]).items():
            by=groups(rs,["retention"])
            keys=set.intersection(*[{(r["family"],r["seed"],r["index"]) for r in part if r["status"]=="valid"} for part in by.values()])
            docs.extend([f"**{case} · giữ bonus khi đổi đích**",
                         dynamic_table(["Retention","Hợp lệ/lượt","N ghép","TB ô ghép"],[(ret,f"{sum(r['status']=='valid' for r in part)}/{len(part)}",len(keys),
                         avg(r["length"] for r in part if (r["family"],r["seed"],r["index"]) in keys)) for (ret,),part in sorted(by.items())])])
    docs.extend(["## B · Robot đi theo đường riêng",
                 "Sau thay đổi, mọi solver cùng dùng chính sách reuse hoặc always. Các robot có thể ở vị trí khác nhau; quãng đường dưới đây chỉ gồm các đoạn đã thực đi."])
    sim=[e for e in episodes if e["protocol"]=="B"]
    bstats=[]
    for (a,policy),eps in groups(sim,["algorithm","policy"]).items():
        n=sum(e["processed"] for e in eps)
        reused=sum(e["reused"] for e in eps)
        bstats.append((NAMES[a],policy,len(eps),sum(e["completed"] for e in eps),sum(e["pending"] for e in eps),
                       sum(e["replans"] for e in eps),reused,100*reused/n if n else None,avg(e["travel"] for e in eps),
                       sum(e["collisions"] for e in eps)))
    docs.append(dynamic_table(["Solver","Chính sách","Episode","Đến đích","Event chưa xử lý","Gọi lại","Tránh gọi","Reuse %","TB ô đi","Va chạm"],bstats))
    docs.append(dynamic_table(["Solver","Chính sách","N phản hồi thành công","TB phản hồi (ms)","N thất bại","TB tới lỗi (ms)"],
                      [(NAMES[s["algorithm"]],s["policy"],s["success_n"],s["success_mean"],s["failure_n"],
                        s["failure_mean"]) for s in summaries if s["protocol"]=="B"]))
    if bstats:
        names.append(bars(figs,"07-reuse","Mô phỏng · số lần gọi lại, số lần tránh gọi và % reuse (theo nhãn)",
                          [(f"{label} {p} · {unit}",a,v) for label,p,n,c,k,calls,reuse,rate,d,col in bstats
                           for a in [next(a for a in DYNAMIC_COLORS if NAMES[a]==label)]
                           for unit,v in (("gọi",calls),("tránh",reuse),("%",rate)) if v is not None]))
    docs+=["## Hình từ các lần đo",*["!["+n+"](figures/"+n+".svg)" for n in sorted(names)],
           "## Giới hạn",
           "A* và Theta* khởi động lại. Cả bốn solver có quyền dùng lại đường ở chính sách reuse. ACO thích nghi giữ bonus giữa lần gọi; "
           "ký ức có thể hữu ích hoặc gây lệch tìm kiếm. D* Lite và LPA* nằm ngoài phép so sánh. Hai layout cố định, các ca có chủ đích và số seed hữu hạn "
           "giới hạn khả năng suy rộng. Kết quả trên ACO chạy lại không chứng minh ưu thế trước heuristic gia tăng. Thời điểm checkpoint trong B phụ thuộc quỹ đạo.",
           "[Lượt đo](event_results.csv) · [Episode](benchmark_results.csv) · [Thống kê thời gian](summary.csv) · [Thiết kế](../../../README.md#thực-nghiệm-động)"]
    (out/"benchmark_report.md").write_text("\n\n".join(docs)+"\n",encoding="utf-8")


def run_dynamic(args):
    specs=json.loads(SCENARIOS.read_text())
    summaries,rows,evidence=[],[],{}
    planned = 0
    for family,spec in specs.items():
        for case in spec["cases"]:
            category="goal" if case in ("D05","D06") else "obstacles"
            if args.case and args.case!=case or args.category and args.category!=category:
                continue
            for protocol in ([args.protocol] if args.protocol else ["A","B"]):
                for policy in (["always"] if protocol=="A" else ["reuse","always"]):
                    for seed in TC13_SEEDS:
                        for a in ([args.algorithm] if args.algorithm else ALGOS):
                            for var,rounds,ret in variants(a,protocol,case):
                                planned += 1
                                if args.dry_run:
                                    continue
                                summary,events=episode(spec,family,case,protocol,policy,a,seed,var,rounds,ret,evidence)
                                summaries.append(summary)
                                rows.extend(events)
        if not args.dry_run:
            print(family,len(summaries),"episodes",flush=True)
    if args.dry_run and planned:
        print("TC13", planned, "episodes planned")
        return
    if not summaries:
        raise ValueError("No matching TC13 scenarios")
    name="-".join(x for x in ("representative",args.algorithm,args.protocol,args.category,args.case) if x)
    out=args.output_dir/"dynamic"/name
    out.mkdir(parents=True,exist_ok=True)
    export(out/"benchmark_results.csv",summaries)
    export(out/"event_results.csv",rows)
    metadata=dict(case_id="TC13",profile="representative",command=sys.argv[1:],seeds=TC13_SEEDS,aco=PARAMS,workers=1,
                  python=sys.version,system=platform.platform(),clock="perf_counter_ns",episodes=len(summaries),
                  baseline="origin/feat/aco 1d36106",astar_open="BinaryMinHeap")
    (out/"metadata.json").write_text(json.dumps(metadata,indent=2),encoding="utf-8")
    report(out,summaries,rows,evidence)





def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--dataset", choices=("all","custom","movingai"), default="all")
    cli.add_argument("--full", action="store_true", help="run the full schedule (default)")
    cli.add_argument("--case-id")
    cli.add_argument("--algorithm", choices=ALGOS)
    cli.add_argument("--config")
    cli.add_argument("--output-dir", type=Path, default=RESULT)
    for flag in ("resume", "report-only", "verify-data", "dry-run"):
        cli.add_argument("--"+flag, action="store_true")
    cli.add_argument("--protocol", choices=("A","B"), help="TC13 replay or robot navigation")
    cli.add_argument("--category", choices=("obstacles","goal"))
    cli.add_argument("--case", choices=[f"D{i:02}" for i in range(1,8)], help="TC13 event scenario")
    args = cli.parse_args()
    tc13 = args.case_id == "TC13"
    if tc13 and (args.dataset != "all" or args.config or args.resume or args.verify_data or args.report_only):
        cli.error("TC13 accepts --full, --case, --algorithm, --protocol, --category, --dry-run and --output-dir")
    if not tc13 and (args.protocol or args.category or args.case or args.algorithm == "adaptive"):
        cli.error("Dynamic options require --case-id TC13")
    try:
        if tc13:
            run_dynamic(args)
            return
        if args.report_only:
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
        if args.dataset == "all" and not any((args.case_id, args.config, args.algorithm, args.verify_data)):
            run_dynamic(args)
    except (ValueError, OSError, sqlite3.Error) as exc:
        cli.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
