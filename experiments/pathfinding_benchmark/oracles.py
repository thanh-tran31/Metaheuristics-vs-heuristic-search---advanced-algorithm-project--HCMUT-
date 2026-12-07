"""Independent shortest paths on the strict grid and the cell-center visibility graph."""
from collections import deque
from fractions import Fraction
from heapq import heappop, heappush
import math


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
