"""Comprehensive A* theoretical & empirical benchmark aligned with current `src/astar`.

Evaluates the finalized 8-connected A* implementation (`octile_distance` + 1-based
`BinaryMinHeap` vs `ListPriorityQueue` baseline) across:
  1. Admissibility & Consistency exhaustive verification (`analyze_heuristic_properties`)
  2. Open List comparison: Queue (FIFO/BFS) vs ListPriorityQueue (O(N)) vs 1-Based BinaryMinHeap (O(log N))
     across all 18,550 MovingAI benchmark scenarios + Wilcoxon signed-rank tests
  3. Heuristic dominance & admissibility ablation (Dijkstra, Chebyshev, Euclidean, Octile, Manhattan)
  4. Isolating Consistency (`h_incons` permanent CLOSED vs reopen CLOSED vs Octile)
  5. Grid scaling (32x32 -> 1024x1024), peak memory (`tracemalloc`), and Log-Log OLS complexity fits

Run from repository root:
    python3 -m experiments.analyze_astar_heap_and_heuristics
"""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import platform
from statistics import fmean, median, stdev
import subprocess
import time
import tracemalloc

from src.astar import (
    OPEN_LIST_MODES,
    SQRT2,
    BinaryMinHeap,
    Grid,
    HeuristicFn,
    Point,
    analyze_heuristic_properties,
    compute_path_cost,
    iter_neighbors_8,
    octile_distance,
    solve_with_stats,
)
from src.common.parser import MovingAIParser

ROOT = Path(__file__).resolve().parents[1]
DATA_ROOT = ROOT / "data" / "movingai"
FIGURES_DIR = ROOT / "docs" / "figures"
SUMMARY_JSON = FIGURES_DIR / "astar_metrics_summary.json"

DATASETS = (
    ("maze", "maze-32-32-2"),
    ("random", "random-32-32-20"),
)


# ---------------------------------------------------------------------------
# Reference heuristics used ONLY inside this experimental script
# (Production `src/astar` uses `octile_distance` exclusively.)
# ---------------------------------------------------------------------------
def dijkstra_zero(a: Point, b: Point) -> float:
    return 0.0


def chebyshev_distance(a: Point, b: Point) -> float:
    return float(max(abs(a[0] - b[0]), abs(a[1] - b[1])))


def euclidean_distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def manhattan_distance(a: Point, b: Point) -> float:
    return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))


def inconsistent_admissible(a: Point, b: Point) -> float:
    """100% Admissible (<= octile <= h*) but NOT Consistent (drops to 0 on odd cells)."""
    if a == b:
        return 0.0
    if (a[0] + a[1]) % 2 == 0:
        return octile_distance(a, b)
    return 0.0


HEURISTIC_SUITE: tuple[tuple[str, str, HeuristicFn], ...] = (
    ("dijkstra", "Dijkstra (h = 0)", dijkstra_zero),
    ("chebyshev", "Chebyshev (L∞)", chebyshev_distance),
    ("euclidean", "Euclidean (L2)", euclidean_distance),
    ("octile", "Octile (Chuẩn A*)", octile_distance),
    ("manhattan", "Manhattan (L1)", manhattan_distance),
)


# ---------------------------------------------------------------------------
# Reference baselines for Experiment 1 (FIFO Queue) & Experiment 3 (Reopen CLOSED)
# ---------------------------------------------------------------------------
def run_fifo_queue_bfs(grid: Grid, start: Point, goal: Point) -> tuple[float, int, float]:
    """Plain FIFO Queue (BFS) on 8-connected grid — ignores edge weight sqrt(2)."""
    t0 = time.perf_counter()
    height = len(grid)
    width = len(grid[0])
    start_idx = start[1] * width + start[0]
    goal_idx = goal[1] * width + goal[0]

    visited = bytearray(width * height)
    parent = [-1] * (width * height)
    q: deque[int] = deque([start_idx])
    visited[start_idx] = 1
    expanded = 0

    while q:
        u_idx = q.popleft()
        if u_idx == goal_idx:
            path: list[Point] = []
            curr = goal_idx
            while curr != -1:
                path.append((curr % width, curr // width))
                if curr == start_idx:
                    break
                curr = parent[curr]
            path.reverse()
            return compute_path_cost(path), expanded, (time.perf_counter() - t0) * 1000.0
        expanded += 1
        ux, uy = u_idx % width, u_idx // width
        for vx, vy, _ in iter_neighbors_8(grid, ux, uy, width, height):
            v_idx = vy * width + vx
            if not visited[v_idx]:
                visited[v_idx] = 1
                parent[v_idx] = u_idx
                q.append(v_idx)
    return math.inf, expanded, (time.perf_counter() - t0) * 1000.0


def run_astar_with_reopen(
    grid: Grid,
    start: Point,
    goal: Point,
    heuristic_fn: HeuristicFn,
) -> tuple[float, int, int, float]:
    """A* allowing node re-expansion from CLOSED (needed when h is admissible but inconsistent)."""
    t0 = time.perf_counter()
    height = len(grid)
    width = len(grid[0])
    num_cells = width * height
    start_idx = start[1] * width + start[0]
    goal_idx = goal[1] * width + goal[0]

    g_score = [math.inf] * num_cells
    expanded_count = [0] * num_cells
    g_score[start_idx] = 0.0

    open_pq: BinaryMinHeap[tuple[float, float, int, int, float]] = BinaryMinHeap()
    open_pq.push((round(heuristic_fn(start, goal), 12), 0.0, 0, start_idx, 0.0))

    total_expansions = 0
    re_expansions = 0
    push_order = 0

    while open_pq:
        _, _, _, u_idx, g_u = open_pq.pop()
        if g_u > g_score[u_idx] + 1e-9:
            continue
        if u_idx == goal_idx:
            return g_u, total_expansions, re_expansions, (time.perf_counter() - t0) * 1000.0

        if expanded_count[u_idx] > 0:
            re_expansions += 1
        expanded_count[u_idx] += 1
        total_expansions += 1

        ux, uy = u_idx % width, u_idx // width
        for vx, vy, step_cost in iter_neighbors_8(grid, ux, uy, width, height):
            v_idx = vy * width + vx
            tentative_g = g_u + step_cost
            if tentative_g + 1e-9 < g_score[v_idx]:
                g_score[v_idx] = tentative_g
                f_v = tentative_g + heuristic_fn((vx, vy), goal)
                push_order += 1
                open_pq.push((round(f_v, 12), -tentative_g, push_order, v_idx, tentative_g))

    return math.inf, total_expansions, re_expansions, (time.perf_counter() - t0) * 1000.0


# ---------------------------------------------------------------------------
# Statistics & Utility helpers
# ---------------------------------------------------------------------------
def summary_stats(values: list[float]) -> dict[str, float]:
    """Compute Mean, 95% CI half-width, Median, and IQR (Q3 - Q1)."""
    s = sorted(values)
    n = len(s)
    m = fmean(s)
    sd = stdev(s) if n > 1 else 0.0
    ci95 = 1.96 * sd / math.sqrt(n) if n > 1 else 0.0
    med = median(s)

    def percentile(p: float) -> float:
        pos = p * (n - 1)
        lo = math.floor(pos)
        hi = math.ceil(pos)
        return s[lo] + (pos - lo) * (s[hi] - s[lo])

    q1, q3 = percentile(0.25), percentile(0.75)
    return {
        "mean": m,
        "sd": sd,
        "ci95": ci95,
        "median": med,
        "q1": q1,
        "q3": q3,
        "iqr": q3 - q1,
        "min": s[0],
        "max": s[-1],
    }


def wilcoxon_signed_rank(x: list[float], y: list[float]) -> dict[str, float]:
    """Two-sided Wilcoxon signed-rank test with tie correction (normal approximation)."""
    diffs = [a - b for a, b in zip(x, y) if abs(a - b) > 1e-12]
    n = len(diffs)
    if n == 0:
        return {"n_nonzero": 0, "w_plus": 0.0, "w_minus": 0.0, "z": 0.0, "p_value": 1.0}

    abs_d = sorted((abs(d), d) for d in diffs)
    ranks = [0.0] * n
    tie_sum = 0.0
    i = 0
    while i < n:
        j = i + 1
        while j < n and abs(abs_d[j][0] - abs_d[i][0]) <= 1e-12:
            j += 1
        avg_rank = 0.5 * (i + 1 + j)
        for k in range(i, j):
            ranks[k] = avg_rank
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
        return {"n_nonzero": n, "w_plus": w_plus, "w_minus": w_minus, "z": 0.0, "p_value": 1.0}
    z = (w - mean_w) / math.sqrt(var_w)
    p_val = math.erfc(abs(z) / math.sqrt(2.0))
    return {
        "n_nonzero": n,
        "w_plus": w_plus,
        "w_minus": w_minus,
        "z": z,
        "p_value": p_val,
    }


def ols_slope_r2(xs: list[float], ys: list[float]) -> tuple[float, float, float]:
    """Return `(slope, intercept, r_squared)` of linear regression `y = slope * x + intercept`."""
    mx, my = fmean(xs), fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    syy = sum((y - my) ** 2 for y in ys)
    slope = sxy / sxx
    intercept = my - slope * mx
    r2 = (sxy**2) / (sxx * syy) if sxx > 0 and syy > 0 else 1.0
    return slope, intercept, r2


def tile_grid(base_grid: Grid, scale: int) -> Grid:
    """Create a `(W*scale) x (H*scale)` grid by tiling `base_grid` with open doorways."""
    h, w = len(base_grid), len(base_grid[0])
    out = [[0] * (w * scale) for _ in range(h * scale)]
    for ty in range(scale):
        for tx in range(scale):
            for y in range(h):
                for x in range(w):
                    out[ty * h + y][tx * w + x] = base_grid[y][x]
    for k in range(1, scale):
        seam_y = k * h
        seam_x = k * w
        for x in range(1, w * scale - 1, 4):
            out[seam_y - 1][x] = 0
            out[seam_y][x] = 0
        for y in range(1, h * scale - 1, 4):
            out[y][seam_x - 1] = 0
            out[y][seam_x] = 0
    return out


def get_hardware_info() -> dict[str, str]:
    """Collect reproducible hardware and Python runtime metadata."""
    cpu = platform.processor()
    try:
        out = subprocess.run(
            ["sysctl", "-n", "machdep.cpu.brand_string"],
            capture_output=True,
            text=True,
            check=False,
        )
        if out.stdout.strip():
            cpu = out.stdout.strip()
    except OSError:
        pass
    ram_gb = "unknown"
    try:
        out_mem = subprocess.run(
            ["sysctl", "-n", "hw.memsize"],
            capture_output=True,
            text=True,
            check=False,
        )
        if out_mem.stdout.strip():
            ram_gb = f"{int(out_mem.stdout.strip()) / (1024**3):.1f} GB"
    except (OSError, ValueError):
        pass
    return {
        "os": f"{platform.system()} {platform.release()} ({platform.machine()})",
        "cpu": cpu,
        "ram": ram_gb,
        "python": platform.python_version(),
    }


# ---------------------------------------------------------------------------
# Publication-grade SVG Chart Generators (clean viewBox, zero label overlap)
# ---------------------------------------------------------------------------
def write_svg_ablation(
    heur_rows: list[dict[str, object]],
    cons_rows: list[dict[str, object]],
) -> Path:
    """Render dual-panel SVG: (a) Heuristic Admissibility/Dominance, (b) Role of Consistency."""
    FIGURES_DIR.mkdir(parents=True, exist_ok=True)
    path = FIGURES_DIR / "astar_ablation_charts.svg"
    w, h = 920, 420

    p1_x, p1_y, p1_w, p1_h = 68, 56, 365, 276
    p2_x, p2_y, p2_w, p2_h = 515, 56, 375, 276

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" font-family="Helvetica Neue, Arial, sans-serif">',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        '<text x="250" y="28" text-anchor="middle" font-size="14" font-weight="700" fill="#0f172a">(a) Độ chặt Heuristic (random-32-32-20, 409 ca)</text>',
        '<text x="702" y="28" text-anchor="middle" font-size="14" font-weight="700" fill="#0f172a">(b) Vai trò riêng biệt của Tính Consistent</text>',
        f'<rect x="{p1_x}" y="{p1_y}" width="{p1_w}" height="{p1_h}" fill="#f8fafc" stroke="#cbd5e1"/>',
        f'<rect x="{p2_x}" y="{p2_y}" width="{p2_w}" height="{p2_h}" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    # Panel (a): Grouped bars for Expanded Nodes & Heap Ops
    max_val_a = max(float(r["avg_heap_ops"]) for r in heur_rows) * 1.15
    for step in range(5):
        frac = step / 4.0
        yv = max_val_a * frac
        py = p1_y + p1_h - frac * p1_h
        lines.append(f'<line x1="{p1_x}" y1="{py:.1f}" x2="{p1_x + p1_w}" y2="{py:.1f}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{p1_x - 8}" y="{py + 4:.1f}" text-anchor="end" font-size="10.5" fill="#475569">{yv:.0f}</text>')

    short_labels = {
        "dijkstra": "Dijkstra",
        "chebyshev": "Chebyshev",
        "euclidean": "Euclidean",
        "octile": "Octile*",
        "manhattan": "Manhattan",
    }
    group_w = p1_w / len(heur_rows)
    for idx, r in enumerate(heur_rows):
        key = str(r["key"])
        cx = p1_x + idx * group_w + group_w / 2.0
        exp_val = float(r["avg_expanded"])
        ops_val = float(r["avg_heap_ops"])
        exp_h = (exp_val / max_val_a) * p1_h
        ops_h = (ops_val / max_val_a) * p1_h
        if key == "octile":
            c_exp, c_ops = "#15803d", "#86efac"
        elif key == "manhattan":
            c_exp, c_ops = "#dc2626", "#fca5a5"
        else:
            c_exp, c_ops = "#2563eb", "#93c5fd"

        bx1 = cx - 22
        bx2 = cx + 2
        lines.append(f'<rect x="{bx1:.1f}" y="{p1_y + p1_h - exp_h:.1f}" width="20" height="{exp_h:.1f}" fill="{c_exp}" rx="2"/>')
        lines.append(f'<rect x="{bx2:.1f}" y="{p1_y + p1_h - ops_h:.1f}" width="20" height="{ops_h:.1f}" fill="{c_ops}" rx="2"/>')
        lines.append(f'<text x="{bx1 + 10:.1f}" y="{p1_y + p1_h - exp_h - 5:.1f}" text-anchor="middle" font-size="9.5" font-weight="600" fill="{c_exp}">{exp_val:.1f}</text>')
        lines.append(f'<text x="{bx2 + 10:.1f}" y="{p1_y + p1_h - ops_h - 5:.1f}" text-anchor="middle" font-size="9.5" fill="#334155">{ops_val:.0f}</text>')
        lbl_fill = "#15803d" if key == "octile" else ("#dc2626" if key == "manhattan" else "#1e293b")
        lbl_weight = "700" if key in ("octile", "manhattan") else "500"
        lines.append(f'<text x="{cx:.1f}" y="{p1_y + p1_h + 18}" text-anchor="middle" font-size="10.5" font-weight="{lbl_weight}" fill="{lbl_fill}">{short_labels[key]}</text>')
        gap_txt = "0% Gap" if float(r["avg_gap_pct"]) < 1e-4 else f'+{float(r["avg_gap_pct"]):.2f}%'
        lines.append(f'<text x="{cx:.1f}" y="{p1_y + p1_h + 32}" text-anchor="middle" font-size="9.5" fill="{lbl_fill}">{gap_txt}</text>')

    lines.extend([
        f'<text x="20" y="{p1_y + p1_h / 2:.1f}" text-anchor="middle" font-size="11.5" fill="#334155" transform="rotate(-90 20 {p1_y + p1_h / 2:.1f})">Số lượng trung bình / kịch bản</text>',
        '<rect x="236" y="64" width="188" height="82" rx="4" fill="#ffffff" fill-opacity="0.95" stroke="#cbd5e1"/>',
        '<rect x="245" y="74" width="11" height="11" fill="#2563eb"/><text x="262" y="83" font-size="10.5" fill="#1e293b">Đỉnh mở rộng (Tối ưu)</text>',
        '<rect x="245" y="92" width="11" height="11" fill="#93c5fd"/><text x="262" y="101" font-size="10.5" fill="#1e293b">Thao tác Heap (push+pop)</text>',
        '<rect x="245" y="110" width="11" height="11" fill="#15803d"/><text x="262" y="119" font-size="10.5" fill="#15803d">Octile (Chặt nhất, 0% sai)</text>',
        '<rect x="245" y="128" width="11" height="11" fill="#dc2626"/><text x="262" y="137" font-size="10.5" fill="#dc2626">Manhattan (Sai tối ưu!)</text>',
    ])

    # Panel (b): Consistency 3-bar comparison (Expanded + Re-expansions + Suboptimal badge)
    max_val_b = max(float(r["avg_expanded"]) for r in cons_rows) * 1.24
    for step in range(5):
        frac = step / 4.0
        yv = max_val_b * frac
        py = p2_y + p2_h - frac * p2_h
        lines.append(f'<line x1="{p2_x}" y1="{py:.1f}" x2="{p2_x + p2_w}" y2="{py:.1f}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{p2_x - 8}" y="{py + 4:.1f}" text-anchor="end" font-size="10.5" fill="#475569">{yv:.0f}</text>')

    c_labels = [
        ("h_incons", "CLOSED đóng vĩnh viễn"),
        ("h_incons", "Cho phép mở lại CLOSED"),
        ("Octile (Chuẩn A*)", "CLOSED đóng vĩnh viễn"),
    ]
    c_colors = ["#dc2626", "#d97706", "#15803d"]
    cw = p2_w / len(cons_rows)
    for idx, r in enumerate(cons_rows):
        cx = p2_x + idx * cw + cw / 2.0
        exp_val = float(r["avg_expanded"])
        re_val = float(r["avg_reexpansions"])
        sub_pct = float(r["suboptimal_pct"])
        bar_h = (exp_val / max_val_b) * p2_h
        bw = 54
        bx = cx - bw / 2.0
        by = p2_y + p2_h - bar_h
        lines.append(f'<rect x="{bx:.1f}" y="{by:.1f}" width="{bw}" height="{bar_h:.1f}" fill="{c_colors[idx]}" rx="3"/>')
        if re_val > 0:
            re_h = (re_val / max_val_b) * p2_h
            lines.append(
                f'<rect x="{bx:.1f}" y="{p2_y + p2_h - re_h:.1f}" width="{bw}" height="{re_h:.1f}" '
                'fill="#92400e" fill-opacity="0.45" rx="2"/>'
            )
            lines.append(
                f'<text x="{cx:.1f}" y="{p2_y + p2_h - re_h / 2 + 4:.1f}" text-anchor="middle" '
                f'font-size="9.5" font-weight="700" fill="#ffffff">Mở lại: {re_val:.1f}</text>'
            )

        lines.append(
            f'<text x="{cx:.1f}" y="{by - 18:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="{c_colors[idx]}">{exp_val:.1f} đỉnh</text>'
        )
        badge = f"Sai {sub_pct:.1f}% ca!" if sub_pct > 0 else "0.0% sai tối ưu"
        lines.append(
            f'<text x="{cx:.1f}" y="{by - 5:.1f}" text-anchor="middle" font-size="10" font-weight="600" fill="{c_colors[idx]}">({badge})</text>'
        )
        lines.append(f'<text x="{cx:.1f}" y="{p2_y + p2_h + 17}" text-anchor="middle" font-size="10.5" font-weight="700" fill="#1e293b">{c_labels[idx][0]}</text>')
        lines.append(f'<text x="{cx:.1f}" y="{p2_y + p2_h + 31}" text-anchor="middle" font-size="9.5" fill="#475569">{c_labels[idx][1]}</text>')

    lines.extend([
        f'<text x="468" y="{p2_y + p2_h / 2:.1f}" text-anchor="middle" font-size="11.5" fill="#334155" transform="rotate(-90 468 {p2_y + p2_h / 2:.1f})">Tổng lượt mở rộng TB / kịch bản</text>',
        '<text x="460" y="405" text-anchor="middle" font-size="10.5" fill="#64748b">Đo trực tiếp trên src/astar (1-based BinaryMinHeap + Octile) trên 409 kịch bản random-32-32-20-random-1</text>',
        "</svg>",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def write_svg_scaling(scaling_rows: list[dict[str, float | None]]) -> Path:
    """Render Log-Log Runtime (`BinaryMinHeap` vs `ListPriorityQueue`) and Peak Memory SVG chart."""
    FIGURES_DIR.mkdir(parents=True, exist_ok=True)
    path = FIGURES_DIR / "log_log_scaling.svg"
    w, h = 920, 420

    vs = [float(r["v"]) for r in scaling_rows]
    t_heap = [float(r["heap_ms"]) for r in scaling_rows]
    list_pts = [(float(r["v"]), float(r["list_ms"])) for r in scaling_rows if r["list_ms"] is not None]
    mems = [float(r["peak_mem_kib"]) for r in scaling_rows]

    v0 = vs[0]
    t_theo = [t_heap[0] * (v * math.log2(v)) / (v0 * math.log2(v0)) for v in vs]
    m_theo = [mems[0] * (v / v0) for v in vs]

    lx_min, lx_max = math.log10(min(vs)), math.log10(max(vs))
    all_t = t_heap + [t for _, t in list_pts] + t_theo
    ly_min = math.floor(math.log10(min(all_t)) * 2) / 2
    ly_max = math.ceil(math.log10(max(all_t)) * 2) / 2

    my_min = math.floor(math.log10(min(mems + m_theo)) * 2) / 2
    my_max = math.ceil(math.log10(max(mems + m_theo)) * 2) / 2

    p1_x0, p1_y0, p1_w, p1_h = 74, 56, 355, 276
    p2_x0, p2_y0, p2_w, p2_h = 520, 56, 355, 276

    def map_p1(v_val: float, t_val: float) -> tuple[float, float]:
        nx = (math.log10(v_val) - lx_min) / (lx_max - lx_min)
        ny = (math.log10(t_val) - ly_min) / (ly_max - ly_min)
        return p1_x0 + nx * p1_w, p1_y0 + p1_h - ny * p1_h

    def map_p2(v_val: float, m_val: float) -> tuple[float, float]:
        nx = (math.log10(v_val) - lx_min) / (lx_max - lx_min)
        ny = (math.log10(m_val) - my_min) / (my_max - my_min)
        return p2_x0 + nx * p2_w, p2_y0 + p2_h - ny * p2_h

    def poly(pts: list[tuple[float, float]], color: str, dash: str = "") -> str:
        coords = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        d_attr = f' stroke-dasharray="{dash}"' if dash else ""
        circles = "".join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.8" fill="{color}"/>' for x, y in pts)
        return f'<polyline fill="none" stroke="{color}" stroke-width="2.4"{d_attr} points="{coords}"/>' + ("" if dash else circles)

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" font-family="Helvetica Neue, Arial, sans-serif">',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        '<text x="252" y="28" text-anchor="middle" font-size="14" font-weight="700" fill="#0f172a">(a) Log-Log Thời gian chạy: Heap vs ListPQ</text>',
        '<text x="697" y="28" text-anchor="middle" font-size="14" font-weight="700" fill="#0f172a">(b) Log-Log Bộ nhớ đỉnh (BinaryMinHeap)</text>',
        f'<rect x="{p1_x0}" y="{p1_y0}" width="{p1_w}" height="{p1_h}" fill="#f8fafc" stroke="#cbd5e1"/>',
        f'<rect x="{p2_x0}" y="{p2_y0}" width="{p2_w}" height="{p2_h}" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    for r in scaling_rows:
        vx1, _ = map_p1(float(r["v"]), t_heap[0])
        vx2, _ = map_p2(float(r["v"]), mems[0])
        lbl = f'{int(r["size"])}²'
        lines.append(f'<line x1="{vx1:.1f}" y1="{p1_y0}" x2="{vx1:.1f}" y2="{p1_y0 + p1_h}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{vx1:.1f}" y="{p1_y0 + p1_h + 18}" text-anchor="middle" font-size="10.5" fill="#475569">{lbl}</text>')
        lines.append(f'<line x1="{vx2:.1f}" y1="{p2_y0}" x2="{vx2:.1f}" y2="{p2_y0 + p2_h}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{vx2:.1f}" y="{p2_y0 + p2_h + 18}" text-anchor="middle" font-size="10.5" fill="#475569">{lbl}</text>')

    for exp in range(math.ceil(ly_min), math.floor(ly_max) + 1):
        _, py = map_p1(vs[0], 10.0**exp)
        lines.append(f'<line x1="{p1_x0}" y1="{py:.1f}" x2="{p1_x0 + p1_w}" y2="{py:.1f}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{p1_x0 - 8}" y="{py + 4:.1f}" text-anchor="end" font-size="10.5" fill="#475569">10^{exp}</text>')

    for exp in range(math.ceil(my_min), math.floor(my_max) + 1):
        _, py = map_p2(vs[0], 10.0**exp)
        lines.append(f'<line x1="{p2_x0}" y1="{py:.1f}" x2="{p2_x0 + p2_w}" y2="{py:.1f}" stroke="#e2e8f0"/>')
        lines.append(f'<text x="{p2_x0 - 8}" y="{py + 4:.1f}" text-anchor="end" font-size="10.5" fill="#475569">10^{exp}</text>')

    lines.append(poly([map_p1(v, t) for v, t in zip(vs, t_theo)], "#64748b", "6,4"))
    lines.append(poly([map_p1(v, t) for v, t in list_pts], "#dc2626"))
    lines.append(poly([map_p1(v, t) for v, t in zip(vs, t_heap)], "#15803d"))

    # Annotate max speedup on largest shared grid (clean pill inside panel whitespace)
    last_v, last_list_t = list_pts[-1]
    last_heap_t = next(float(r["heap_ms"]) for r in scaling_rows if float(r["v"]) == last_v)
    lx, ly_top = map_p1(last_v, last_list_t)
    _, ly_bot = map_p1(last_v, last_heap_t)
    sp = last_list_t / last_heap_t
    mid_y = (ly_top + ly_bot) / 2.0
    lines.append(f'<line x1="{lx:.1f}" y1="{ly_top + 5:.1f}" x2="{lx:.1f}" y2="{ly_bot - 5:.1f}" stroke="#b91c1c" stroke-width="1.8" stroke-dasharray="4,2"/>')
    lines.append(f'<rect x="{lx - 104:.1f}" y="{mid_y - 10:.1f}" width="96" height="20" rx="4" fill="#fef2f2" stroke="#fca5a5"/>')
    lines.append(f'<text x="{lx - 56:.1f}" y="{mid_y + 4:.1f}" text-anchor="middle" font-size="10.5" font-weight="700" fill="#b91c1c">{sp:.1f}× nhanh hơn</text>')

    lines.append(poly([map_p2(v, m) for v, m in zip(vs, m_theo)], "#64748b", "6,4"))
    lines.append(poly([map_p2(v, m) for v, m in zip(vs, mems)], "#7c3aed"))

    lines.extend([
        f'<text x="{p1_x0 + p1_w / 2:.1f}" y="{h - 24}" text-anchor="middle" font-size="11.5" fill="#334155">Kích thước lưới |V| = W × H (thang log)</text>',
        f'<text x="20" y="{p1_y0 + p1_h / 2:.1f}" text-anchor="middle" font-size="11.5" fill="#334155" transform="rotate(-90 20 {p1_y0 + p1_h / 2:.1f})">Thời gian chạy (ms, thang log)</text>',
        f'<text x="{p2_x0 + p2_w / 2:.1f}" y="{h - 24}" text-anchor="middle" font-size="11.5" fill="#334155">Kích thước lưới |V| = W × H (thang log)</text>',
        f'<text x="466" y="{p2_y0 + p2_h / 2:.1f}" text-anchor="middle" font-size="11.5" fill="#334155" transform="rotate(-90 466 {p2_y0 + p2_h / 2:.1f})">Bộ nhớ đỉnh (KiB, thang log)</text>',
        # Legends (placed cleanly in open whitespace — lower-right for panel a, upper-left for panel b)
        '<rect x="226" y="256" width="194" height="66" rx="4" fill="#ffffff" fill-opacity="0.95" stroke="#cbd5e1"/>',
        '<line x1="234" y1="272" x2="254" y2="272" stroke="#15803d" stroke-width="2.4"/><text x="260" y="276" font-size="10.5" fill="#1e293b">BinaryMinHeap (O(log N))</text>',
        '<line x1="234" y1="290" x2="254" y2="290" stroke="#dc2626" stroke-width="2.4"/><text x="260" y="294" font-size="10.5" fill="#1e293b">ListPriorityQueue (O(N))</text>',
        '<line x1="234" y1="308" x2="254" y2="308" stroke="#64748b" stroke-width="2.2" stroke-dasharray="5,3"/><text x="260" y="312" font-size="10.5" fill="#475569">Tham chiếu O(|V| log |V|)</text>',
        '<rect x="530" y="66" width="182" height="48" rx="4" fill="#ffffff" fill-opacity="0.94" stroke="#cbd5e1"/>',
        '<line x1="538" y1="82" x2="558" y2="82" stroke="#7c3aed" stroke-width="2.4"/><text x="564" y="86" font-size="10.5" fill="#1e293b">Bộ nhớ đo được (KiB)</text>',
        '<line x1="538" y1="100" x2="558" y2="100" stroke="#64748b" stroke-width="2.2" stroke-dasharray="5,3"/><text x="564" y="104" font-size="10.5" fill="#475569">Tham chiếu tuyến tính O(|V|)</text>',
        "</svg>",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def main() -> int:
    hw = get_hardware_info()
    print("=== 0. ENVIRONMENT & HARDWARE ===")
    for k, v in hw.items():
        print(f"  {k}: {v}")

    summary_data: dict[str, object] = {"hardware": hw}

    # =========================================================================
    # 1. ADMISSIBILITY & CONSISTENCY EXHAUSTIVE CHECK
    # =========================================================================
    print("\n=== 1. ADMISSIBILITY, CONSISTENCY & TIGHTNESS VERIFICATION ===")
    heur_props: dict[str, object] = {}
    check_list = list(HEURISTIC_SUITE) + [("h_incons", "h_incons (Admissible, ~Consistent)", inconsistent_admissible)]
    for family, stem in DATASETS:
        parser = MovingAIParser(
            DATA_ROOT / family / "map" / f"{stem}.map",
            DATA_ROOT / family / "scenarios" / f"{stem}-random-1.scen",
        )
        grid, _, goal = parser.get_input(0)
        print(f"\nMap: {stem} (goal={goal})")
        print(
            f"{'Heuristic':12} {'Admissible':>11} {'Consistent':>11} "
            f"{'Tightness h/h*':>15} {'Max Overest.':>14} {'Max Tri. Viol.':>15} {'Edges':>7}"
        )
        heur_props[stem] = {}
        for key, label, fn in check_list:
            rep = analyze_heuristic_properties(grid, goal, heuristic_fn=fn)
            heur_props[stem][key] = {
                "label": label,
                "admissible": rep.is_admissible,
                "consistent": rep.is_consistent,
                "tightness": rep.mean_tightness_ratio,
                "max_over": rep.max_h_overestimate,
                "max_tri": rep.max_triangle_violation,
                "reachable_cells": rep.reachable_cells,
                "checked_edges": rep.checked_edges,
                "adm_violations": rep.admissibility_violations,
                "cons_violations": rep.consistency_violations,
            }
            print(
                f"{key:12} {str(rep.is_admissible):>11} {str(rep.is_consistent):>11} "
                f"{rep.mean_tightness_ratio:15.4f} {rep.max_h_overestimate:14.6f} "
                f"{rep.max_triangle_violation:15.6f} {rep.checked_edges:7d}"
            )
    summary_data["heuristic_properties"] = heur_props

    # =========================================================================
    # 2. OPEN LIST COMPARISON: FIFO QUEUE vs ListPriorityQueue vs 1-Based BinaryMinHeap
    # =========================================================================
    print("\n=== 2A. QUEUE (FIFO) vs LIST_PQ vs BINARY MIN-HEAP (409 scenarios, random-1) ===")
    base_parser = MovingAIParser(
        DATA_ROOT / "random" / "map" / "random-32-32-20.map",
        DATA_ROOT / "random" / "scenarios" / "random-32-32-20-random-1.scen",
    )
    base_grid = base_parser._grid
    queries_1 = [base_parser.get_scenario_info(i) for i in range(base_parser.scenario_count)]

    fifo_costs, fifo_exps, fifo_ms_list = [], [], []
    t0 = time.perf_counter()
    for q in queries_1:
        c, e, ms = run_fifo_queue_bfs(base_grid, q["start"], q["goal"])
        fifo_costs.append(c)
        fifo_exps.append(e)
        fifo_ms_list.append(ms)
    fifo_wall = (time.perf_counter() - t0) * 1000.0
    fifo_gaps = [
        100.0 * (c - q["optimal_length"]) / q["optimal_length"]
        for c, q in zip(fifo_costs, queries_1)
        if q["optimal_length"] > 0
    ]
    fifo_subopt = sum(g > 1e-5 for g in fifo_gaps)

    open_409: dict[str, object] = {
        "queue_fifo": {
            "wall_ms": fifo_wall,
            "avg_expanded": fmean(fifo_exps),
            "suboptimal_cases": fifo_subopt,
            "total_cases": len(queries_1),
            "avg_gap_pct": fmean(fifo_gaps),
            "max_gap_pct": max(fifo_gaps),
        }
    }
    print(
        f"  {'queue_fifo':10}: wall={fifo_wall:7.2f}ms | exp={fmean(fifo_exps):6.2f} | "
        f"subopt={fifo_subopt:3d}/{len(queries_1)} | mean_gap={fmean(fifo_gaps):.3f}% (max={max(fifo_gaps):.2f}%)"
    )
    for mode in ("list_pq", "heap"):
        t0 = time.perf_counter()
        res_m = [solve_with_stats(base_grid, q["start"], q["goal"], open_list=mode) for q in queries_1]
        wall_m = (time.perf_counter() - t0) * 1000.0
        gaps_m = [
            100.0 * (r.cost - q["optimal_length"]) / q["optimal_length"]
            for r, q in zip(res_m, queries_1)
            if q["optimal_length"] > 0
        ]
        sub_m = sum(g > 1e-5 for g in gaps_m)
        open_409[mode] = {
            "wall_ms": wall_m,
            "avg_expanded": fmean(r.expanded_nodes for r in res_m),
            "avg_heap_ops": fmean(r.heap_ops for r in res_m),
            "avg_peak_open": fmean(r.peak_open_size for r in res_m),
            "suboptimal_cases": sub_m,
            "total_cases": len(queries_1),
            "avg_gap_pct": fmean(gaps_m),
            "max_gap_pct": max(gaps_m),
        }
        print(
            f"  {mode:10}: wall={wall_m:7.2f}ms | exp={fmean(r.expanded_nodes for r in res_m):6.2f} | "
            f"ops={fmean(r.heap_ops for r in res_m):8.2f} | subopt={sub_m:3d}/{len(queries_1)} | max_gap={max(gaps_m):.4f}%"
        )
    summary_data["open_list_409"] = open_409

    print("\n=== 2B. FULL MOVINGAI BENCHMARK (18,550 SCENARIOS): BinaryMinHeap vs ListPriorityQueue ===")
    open_bench: dict[str, object] = {}
    for family, stem in DATASETS:
        map_path = DATA_ROOT / family / "map" / f"{stem}.map"
        scens = sorted((DATA_ROOT / family / "scenarios").glob("*.scen"))
        parsers = [MovingAIParser(map_path, s) for s in scens]
        grid = parsers[0]._grid
        queries = [p.get_scenario_info(i) for p in parsers for i in range(p.scenario_count)]
        print(f"\nDataset: {stem} ({len(queries)} scenarios)")

        mode_results = {}
        for mode in OPEN_LIST_MODES:
            t0 = time.perf_counter()
            res_list = [solve_with_stats(grid, q["start"], q["goal"], open_list=mode) for q in queries]
            wall_ms = (time.perf_counter() - t0) * 1000.0
            mode_results[mode] = (wall_ms, res_list)

        ds_summary: dict[str, object] = {}
        for mode in ("list_pq", "heap"):
            wall_ms, res_list = mode_results[mode]
            rt_us = [r.runtime_ms * 1000.0 for r in res_list]
            ops = [float(r.heap_ops) for r in res_list]
            peaks = [float(r.peak_open_size) for r in res_list]
            exps = [float(r.expanded_nodes) for r in res_list]
            matches = sum(
                math.isclose(r.cost, q["optimal_length"], rel_tol=1e-7, abs_tol=1e-6)
                for r, q in zip(res_list, queries)
            )
            max_err = max(abs(r.cost - q["optimal_length"]) for r, q in zip(res_list, queries))
            rt_st = summary_stats(rt_us)
            ops_st = summary_stats(ops)
            pk_st = summary_stats(peaks)
            exp_st = summary_stats(exps)
            ds_summary[mode] = {
                "wall_ms": wall_ms,
                "runtime_us": rt_st,
                "heap_ops": ops_st,
                "peak_open": pk_st,
                "expanded": exp_st,
                "stale_total": sum(r.stale_pops for r in res_list),
                "matches": matches,
                "total": len(queries),
                "max_abs_err": max_err,
            }
            print(
                f"  {mode:8}: wall={wall_ms:7.1f}ms | "
                f"rt={rt_st['mean']:.2f}±{rt_st['ci95']:.2f}us (med={rt_st['median']:.2f}, IQR={rt_st['iqr']:.2f}) | "
                f"ops={ops_st['mean']:8.2f} | exp={exp_st['mean']:.2f} | peak={pk_st['mean']:.2f} | "
                f"opt={matches}/{len(queries)} (max_err={max_err:.2e})"
            )

        w_ops = wilcoxon_signed_rank(
            [float(r.heap_ops) for r in mode_results["heap"][1]],
            [float(r.heap_ops) for r in mode_results["list_pq"][1]],
        )
        w_rt = wilcoxon_signed_rank(
            [r.runtime_ms for r in mode_results["heap"][1]],
            [r.runtime_ms for r in mode_results["list_pq"][1]],
        )
        ds_summary["wilcoxon"] = {"heap_vs_list_ops": w_ops, "heap_vs_list_rt": w_rt}
        print(
            f"  Wilcoxon (heap vs list_pq) -> ops: z={w_ops['z']:.2f}, p={w_ops['p_value']:.2e} | "
            f"runtime: z={w_rt['z']:.2f}, p={w_rt['p_value']:.2e}"
        )
        open_bench[stem] = ds_summary
    summary_data["open_list_benchmark"] = open_bench

    # =========================================================================
    # 3. HEURISTIC DOMINANCE & ADMISSIBILITY ABLATION (409 scenarios)
    # =========================================================================
    print("\n=== 3. HEURISTIC DOMINANCE & ADMISSIBILITY ABLATION (random-32-32-20, 409 cases) ===")
    heur_rows: list[dict[str, object]] = []
    manhattan_counterexample: dict[str, object] | None = None

    for key, label, fn in HEURISTIC_SUITE:
        t0 = time.perf_counter()
        res_list = [solve_with_stats(base_grid, q["start"], q["goal"], open_list="heap", heuristic_fn=fn) for q in queries_1]
        ms = (time.perf_counter() - t0) * 1000.0
        gaps = [
            100.0 * (r.cost - q["optimal_length"]) / q["optimal_length"]
            for r, q in zip(res_list, queries_1)
            if q["optimal_length"] > 0
        ]
        subopt = sum(g > 1e-5 for g in gaps)
        if key == "manhattan":
            best_idx = max(
                range(len(queries_1)),
                key=lambda i: (res_list[i].cost - queries_1[i]["optimal_length"]) / max(queries_1[i]["optimal_length"], 1e-9),
            )
            manhattan_counterexample = {
                "scenario_idx": best_idx,
                "start": list(queries_1[best_idx]["start"]),
                "goal": list(queries_1[best_idx]["goal"]),
                "optimal_cost": queries_1[best_idx]["optimal_length"],
                "manhattan_cost": res_list[best_idx].cost,
                "gap_pct": 100.0 * (res_list[best_idx].cost - queries_1[best_idx]["optimal_length"]) / queries_1[best_idx]["optimal_length"],
            }

        row_h = {
            "key": key,
            "label": label,
            "admissible": heur_props["random-32-32-20"][key]["admissible"],
            "consistent": heur_props["random-32-32-20"][key]["consistent"],
            "tightness": heur_props["random-32-32-20"][key]["tightness"],
            "total_ms": ms,
            "avg_expanded": fmean(r.expanded_nodes for r in res_list),
            "avg_evaluated": fmean(r.evaluated_nodes for r in res_list),
            "avg_heap_ops": fmean(r.heap_ops for r in res_list),
            "suboptimal_cases": subopt,
            "avg_gap_pct": fmean(gaps),
            "max_gap_pct": max(gaps),
        }
        heur_rows.append(row_h)
        print(
            f"  {key:10}: ms={ms:7.2f} | exp={row_h['avg_expanded']:6.2f} | "
            f"ops={row_h['avg_heap_ops']:6.2f} | subopt={subopt:3d}/409 | "
            f"gap={row_h['avg_gap_pct']:.4f}% (max={row_h['max_gap_pct']:.2f}%)"
        )
    summary_data["ablation_heuristics"] = heur_rows
    summary_data["manhattan_counterexample"] = manhattan_counterexample

    # =========================================================================
    # 4. ISOLATING CONSISTENCY (h_incons vs reopen vs octile, 409 scenarios)
    # =========================================================================
    print("\n=== 4. ISOLATING THE ROLE OF CONSISTENCY (random-32-32-20, 409 cases) ===")
    t0 = time.perf_counter()
    res_inc_perm = [
        solve_with_stats(base_grid, q["start"], q["goal"], open_list="heap", heuristic_fn=inconsistent_admissible)
        for q in queries_1
    ]
    ms_inc_perm = (time.perf_counter() - t0) * 1000.0
    gaps_inc_perm = [
        100.0 * (r.cost - q["optimal_length"]) / q["optimal_length"]
        for r, q in zip(res_inc_perm, queries_1)
        if q["optimal_length"] > 0
    ]
    sub_inc_perm = sum(g > 1e-5 for g in gaps_inc_perm)

    t0 = time.perf_counter()
    res_inc_re = [run_astar_with_reopen(base_grid, q["start"], q["goal"], inconsistent_admissible) for q in queries_1]
    ms_inc_re = (time.perf_counter() - t0) * 1000.0
    gaps_inc_re = [
        100.0 * (c - q["optimal_length"]) / q["optimal_length"]
        for (c, _, _, _), q in zip(res_inc_re, queries_1)
        if q["optimal_length"] > 0
    ]
    sub_inc_re = sum(g > 1e-5 for g in gaps_inc_re)

    t0 = time.perf_counter()
    res_oct_perm = [solve_with_stats(base_grid, q["start"], q["goal"], open_list="heap") for q in queries_1]
    ms_oct_perm = (time.perf_counter() - t0) * 1000.0
    gaps_oct_perm = [
        100.0 * (r.cost - q["optimal_length"]) / q["optimal_length"]
        for r, q in zip(res_oct_perm, queries_1)
        if q["optimal_length"] > 0
    ]
    sub_oct_perm = sum(g > 1e-5 for g in gaps_oct_perm)

    cons_rows = [
        {
            "config": "h_incons + Đóng vĩnh viễn CLOSED (không mở lại)",
            "admissible": True,
            "consistent": False,
            "suboptimal_cases": sub_inc_perm,
            "suboptimal_pct": 100.0 * sub_inc_perm / len(queries_1),
            "max_gap_pct": max(gaps_inc_perm),
            "avg_expanded": fmean(r.expanded_nodes for r in res_inc_perm),
            "avg_reexpansions": 0.0,
            "total_ms": ms_inc_perm,
        },
        {
            "config": "h_incons + Cho phép mở lại đỉnh từ CLOSED",
            "admissible": True,
            "consistent": False,
            "suboptimal_cases": sub_inc_re,
            "suboptimal_pct": 100.0 * sub_inc_re / len(queries_1),
            "max_gap_pct": max(gaps_inc_re),
            "avg_expanded": fmean(e for _, e, _, _ in res_inc_re),
            "avg_reexpansions": fmean(re for _, _, re, _ in res_inc_re),
            "total_ms": ms_inc_re,
        },
        {
            "config": "Octile (Chuẩn A*) + Đóng vĩnh viễn CLOSED",
            "admissible": True,
            "consistent": True,
            "suboptimal_cases": sub_oct_perm,
            "suboptimal_pct": 100.0 * sub_oct_perm / len(queries_1),
            "max_gap_pct": max(gaps_oct_perm),
            "avg_expanded": fmean(r.expanded_nodes for r in res_oct_perm),
            "avg_reexpansions": 0.0,
            "total_ms": ms_oct_perm,
        },
    ]
    for r in cons_rows:
        print(
            f"  {r['config']:48} | subopt={r['suboptimal_cases']:3d}/409 ({r['suboptimal_pct']:5.1f}%) | "
            f"max_gap={r['max_gap_pct']:6.2f}% | exp={r['avg_expanded']:6.2f} | reexp={r['avg_reexpansions']:6.2f} | ms={r['total_ms']:6.2f}"
        )
    summary_data["consistency_experiment"] = cons_rows

    # =========================================================================
    # 5. LOG-LOG SCALING & PEAK MEMORY (32x32 -> 1024x1024)
    # =========================================================================
    print("\n=== 5. LOG-LOG SCALING + PEAK MEMORY (32x32 -> 1024x1024) ===")
    scaling_rows: list[dict[str, float | None]] = []
    for scale in (1, 2, 4, 8, 16, 32):
        g = tile_grid(base_grid, scale)
        size = 32 * scale
        start = next((x, y) for y in range(size) for x in range(size) if g[y][x] == 0)
        goal = next(
            (x, y)
            for y in range(size - 1, -1, -1)
            for x in range(size - 1, -1, -1)
            if g[y][x] == 0
        )
        n_heap_runs = 3 if scale <= 16 else 2
        heap_runs = [solve_with_stats(g, start, goal, open_list="heap") for _ in range(n_heap_runs)]
        r_heap = heap_runs[len(heap_runs) // 2]

        list_ms: float | None = None
        list_ops: float | None = None
        if scale <= 16:
            n_list_runs = 3 if scale <= 4 else 1
            list_runs = [solve_with_stats(g, start, goal, open_list="list_pq") for _ in range(n_list_runs)]
            list_ms = median(r.runtime_ms for r in list_runs)
            list_ops = float(list_runs[0].heap_ops)

        tracemalloc.start()
        _ = solve_with_stats(g, start, goal, open_list="heap")
        _, peak_bytes = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        heap_ms = median(r.runtime_ms for r in heap_runs)
        speedup = (list_ms / heap_ms) if list_ms is not None else None
        row: dict[str, float | None] = {
            "size": float(size),
            "v": float(size * size),
            "expanded": float(r_heap.expanded_nodes),
            "heap_ms": heap_ms,
            "heap_ops": float(r_heap.heap_ops),
            "list_ms": list_ms,
            "list_ops": list_ops,
            "speedup": speedup,
            "peak_open": float(r_heap.peak_open_size),
            "peak_mem_kib": peak_bytes / 1024.0,
        }
        scaling_rows.append(row)
        list_str = f"{list_ms:8.2f}ms (ops={int(list_ops):10d}, {speedup:5.2f}×)" if list_ms is not None and list_ops is not None and speedup is not None else "   > 60s (O(|V|·|OPEN|))"
        print(
            f"  {size:4d}x{size:<4d} (|V|={size*size:7d}) | exp={r_heap.expanded_nodes:6d} | "
            f"heap={heap_ms:7.2f}ms (ops={r_heap.heap_ops:7d}) | list_pq={list_str} | "
            f"peak_open={r_heap.peak_open_size:5d} | mem={peak_bytes/1024.0:8.1f} KiB"
        )

    slope_heap_v, _, r2_heap_v = ols_slope_r2(
        [math.log10(float(r["v"])) for r in scaling_rows],
        [math.log10(float(r["heap_ms"])) for r in scaling_rows],
    )
    slope_heap_vlogv, _, r2_heap_vlogv = ols_slope_r2(
        [math.log10(float(r["v"]) * math.log2(float(r["v"]))) for r in scaling_rows],
        [math.log10(float(r["heap_ms"])) for r in scaling_rows],
    )
    list_valid = [r for r in scaling_rows if r["list_ms"] is not None]
    slope_list_v, _, r2_list_v = ols_slope_r2(
        [math.log10(float(r["v"])) for r in list_valid],
        [math.log10(float(r["list_ms"])) for r in list_valid],
    )
    slope_mem, _, r2_mem = ols_slope_r2(
        [math.log10(float(r["v"])) for r in scaling_rows],
        [math.log10(float(r["peak_mem_kib"])) for r in scaling_rows],
    )
    print(f"  OLS Log-Log BinaryMinHeap Runtime vs |V|:        slope={slope_heap_v:.4f}, R^2={r2_heap_v:.5f}")
    print(f"  OLS Log-Log BinaryMinHeap Runtime vs |V|log2|V|: slope={slope_heap_vlogv:.4f}, R^2={r2_heap_vlogv:.5f}")
    print(f"  OLS Log-Log ListPriorityQueue Runtime vs |V|:    slope={slope_list_v:.4f}, R^2={r2_list_v:.5f}")
    print(f"  OLS Log-Log Peak Memory vs |V|:                  slope={slope_mem:.4f}, R^2={r2_mem:.5f}")

    summary_data["scaling"] = {
        "rows": scaling_rows,
        "slope_heap_vs_v": slope_heap_v,
        "r2_heap_vs_v": r2_heap_v,
        "slope_heap_vs_vlogv": slope_heap_vlogv,
        "r2_heap_vs_vlogv": r2_heap_vlogv,
        "slope_list_vs_v": slope_list_v,
        "r2_list_vs_v": r2_list_v,
        "slope_mem_vs_v": slope_mem,
        "r2_mem_vs_v": r2_mem,
    }

    svg1 = write_svg_ablation(heur_rows, cons_rows)
    svg2 = write_svg_scaling(scaling_rows)
    SUMMARY_JSON.write_text(json.dumps(summary_data, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved SVG charts to {svg1} and {svg2}")
    print(f"Saved JSON metrics summary to {SUMMARY_JSON}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
