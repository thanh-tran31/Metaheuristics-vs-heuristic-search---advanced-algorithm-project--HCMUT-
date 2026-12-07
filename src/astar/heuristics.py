"""Octile heuristic, 8-connected neighbor generation, and Admissible/Consistent analysis."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Iterator

from .heap import BinaryMinHeap

Point = tuple[int, int]
Grid = list[list[int]]
HeuristicFn = Callable[[Point, Point], float]

SQRT2: float = math.sqrt(2.0)
EPSILON: float = 1e-9


@dataclass(frozen=True)
class HeuristicAnalysisReport:
    """Verification summary for admissibility and consistency of a heuristic on a grid."""

    heuristic_name: str
    is_admissible: bool
    is_consistent: bool
    reachable_cells: int
    checked_edges: int
    admissibility_violations: int
    consistency_violations: int
    max_h_overestimate: float
    max_triangle_violation: float
    mean_tightness_ratio: float


def iter_neighbors_8(
    grid: Grid,
    x: int,
    y: int,
    width: int,
    height: int,
) -> Iterator[tuple[int, int, float]]:
    """Yield valid 8-connected neighbors `(nx, ny, step_cost)` obeying no corner-cutting."""
    row = grid[y]
    free_right = x + 1 < width and row[x + 1] == 0
    free_left = x - 1 >= 0 and row[x - 1] == 0
    free_down = y + 1 < height and grid[y + 1][x] == 0
    free_up = y - 1 >= 0 and grid[y - 1][x] == 0

    if free_right:
        yield x + 1, y, 1.0
    if free_left:
        yield x - 1, y, 1.0
    if free_down:
        yield x, y + 1, 1.0
    if free_up:
        yield x, y - 1, 1.0

    if free_right and free_down and grid[y + 1][x + 1] == 0:
        yield x + 1, y + 1, SQRT2
    if free_right and free_up and grid[y - 1][x + 1] == 0:
        yield x + 1, y - 1, SQRT2
    if free_left and free_down and grid[y + 1][x - 1] == 0:
        yield x - 1, y + 1, SQRT2
    if free_left and free_up and grid[y - 1][x - 1] == 0:
        yield x - 1, y - 1, SQRT2


def octile_distance(a: Point, b: Point) -> float:
    """Compute the Octile distance between two 8-connected grid coordinates `(x, y)`."""
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    if dx >= dy:
        return (dx - dy) + SQRT2 * dy
    return (dy - dx) + SQRT2 * dx


def compute_heuristic_matrix(
    grid: Grid,
    goal: Point,
    mode: str = "octile",
) -> list[list[float]]:
    """Precompute a 2D distance matrix `H[y][x]` towards `goal` (`mode='octile'` or `'exact'`)."""
    if not grid or not grid[0]:
        return []

    height = len(grid)
    width = len(grid[0])
    gx, gy = goal
    mode_key = mode.strip().lower()

    matrix: list[list[float]] = [[math.inf] * width for _ in range(height)]
    if not (0 <= gx < width and 0 <= gy < height) or grid[gy][gx] != 0:
        return matrix

    if mode_key == "octile":
        for y in range(height):
            row = grid[y]
            out_row = matrix[y]
            for x in range(width):
                if row[x] == 0:
                    out_row[x] = octile_distance((x, y), goal)
        return matrix

    if mode_key == "exact":
        # Reverse Dijkstra from `goal` using our 1-based BinaryMinHeap
        heap: BinaryMinHeap[tuple[float, int, int]] = BinaryMinHeap()
        matrix[gy][gx] = 0.0
        heap.push((0.0, gx, gy))
        while heap:
            dist_u, x, y = heap.pop()
            if dist_u > matrix[y][x] + EPSILON:
                continue
            for nx, ny, step_cost in iter_neighbors_8(grid, x, y, width, height):
                next_dist = dist_u + step_cost
                if next_dist + EPSILON < matrix[ny][nx]:
                    matrix[ny][nx] = next_dist
                    heap.push((next_dist, nx, ny))
        return matrix

    raise ValueError(f"Unknown heuristic matrix mode '{mode}'. Valid options: octile, exact")


def analyze_heuristic_properties(
    grid: Grid,
    goal: Point,
    heuristic_fn: HeuristicFn = octile_distance,
) -> HeuristicAnalysisReport:
    """Exhaustively check admissibility (`h <= h*`) and consistency (`h(u) <= c + h(v)`)."""
    exact_dist = compute_heuristic_matrix(grid, goal, mode="exact")
    height = len(grid)
    width = len(grid[0]) if height > 0 else 0

    reachable_cells = 0
    checked_edges = 0
    admissibility_violations = 0
    consistency_violations = 0
    max_overestimate = 0.0
    max_tri_violation = 0.0
    tightness_sum = 0.0
    tightness_count = 0

    gx, gy = goal
    if 0 <= gx < width and 0 <= gy < height and grid[gy][gx] == 0:
        goal_h = abs(heuristic_fn(goal, goal))
        if goal_h > EPSILON:
            consistency_violations += 1
            max_tri_violation = max(max_tri_violation, goal_h)

    for y in range(height):
        row = grid[y]
        for x in range(width):
            if row[x] != 0:
                continue
            u = (x, y)
            h_u = heuristic_fn(u, goal)
            h_star_u = exact_dist[y][x]
            if math.isfinite(h_star_u):
                reachable_cells += 1
                over = h_u - h_star_u
                if over > max_overestimate:
                    max_overestimate = over
                if over > EPSILON:
                    admissibility_violations += 1
                if h_star_u > EPSILON:
                    tightness_sum += h_u / h_star_u
                    tightness_count += 1

            for nx, ny, step_cost in iter_neighbors_8(grid, x, y, width, height):
                checked_edges += 1
                tri_diff = h_u - (step_cost + heuristic_fn((nx, ny), goal))
                if tri_diff > max_tri_violation:
                    max_tri_violation = tri_diff
                if tri_diff > EPSILON:
                    consistency_violations += 1

    mean_tightness = tightness_sum / tightness_count if tightness_count > 0 else 1.0
    return HeuristicAnalysisReport(
        heuristic_name=getattr(heuristic_fn, "__name__", "custom"),
        is_admissible=(admissibility_violations == 0),
        is_consistent=(consistency_violations == 0),
        reachable_cells=reachable_cells,
        checked_edges=checked_edges,
        admissibility_violations=admissibility_violations,
        consistency_violations=consistency_violations,
        max_h_overestimate=max_overestimate,
        max_triangle_violation=max_tri_violation,
        mean_tightness_ratio=mean_tightness,
    )


def check_admissibility_and_consistency(
    grid: Grid,
    goal: Point,
    heuristic_fn: HeuristicFn = octile_distance,
) -> tuple[bool, bool]:
    """Return `(is_admissible, is_consistent)` for `heuristic_fn` (default: `octile_distance`)."""
    report = analyze_heuristic_properties(grid, goal, heuristic_fn=heuristic_fn)
    return report.is_admissible, report.is_consistent
