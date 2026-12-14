"""Discrete RRT* variant on integer cell centres with straight-line edges."""

from math import dist
from random import Random

from ._search import Cell


def clear(a: Cell, b: Cell, blocked: set[Cell]) -> bool:
    """Visit every touched cell, counting both sides of an exact corner crossing."""
    x, y = a
    dx, dy = abs(b[0] - x), abs(b[1] - y)
    sx, sy = 1 if x < b[0] else -1, 1 if y < b[1] else -1
    i = j = 0
    while (x, y) not in blocked:
        if i == dx and j == dy:
            return True
        # Compare parametric distances to the next vertical and horizontal boundaries.
        delta = (2 * i + 1) * dy - (2 * j + 1) * dx
        if delta == 0 and ((x + sx, y) in blocked or (x, y + sy) in blocked):
            return False
        if delta <= 0:
            x += sx
            i += 1
        if delta >= 0:
            y += sy
            j += 1
    return False


def rrt_star(
    start: Cell, goal: Cell, width: int, height: int, blocked: set[Cell], rng: Random, samples: int
) -> list[Cell]:
    """Goal-biased sampling with fixed-radius rewiring and derived subtree costs."""
    if start in blocked or goal in blocked:
        return []
    parent: dict[Cell, Cell] = {}
    vertices = {start: None}

    def cost(node: Cell) -> float:
        # Re-evaluate along the current parent chain after any ancestor rewiring.
        total = 0.0
        while node != start:
            p = parent[node]
            total += dist(node, p)
            node = p
        return total

    for _ in range(samples):
        target = goal if rng.random() < 0.1 else (rng.randrange(width), rng.randrange(height))
        if target in vertices:
            continue
        nearest = min(vertices, key=lambda v: dist(v, target))
        fraction = min(1.0, 4 / dist(nearest, target))
        x, y = nearest
        node = (round(x + fraction * (target[0] - x)), round(y + fraction * (target[1] - y)))
        if node in vertices or not clear(nearest, node, blocked):
            continue
        edges = {
            v: dist(v, node) for v in vertices if dist(v, node) <= 5 and clear(v, node, blocked)
        }
        parent[node] = min(edges, key=lambda v: cost(v) + edges[v])
        vertices[node] = None
        new_cost = cost(node)
        for other, distance in edges.items():
            if new_cost + distance < cost(other):
                parent[other] = node

    if goal not in vertices:
        return []
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    return path[::-1]
