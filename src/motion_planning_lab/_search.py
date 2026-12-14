"""Eight-connected grid search independent of world-space inflation."""

from heapq import heappop, heappush
from math import sqrt

Cell = tuple[int, int]
_DIAGONAL = sqrt(2)


def search(
    source: Cell,
    target: Cell,
    width: int,
    height: int,
    blocked: set[Cell],
    *,
    dijkstra: bool = False,
) -> list[Cell]:
    """Eight-connected A* with octile heuristic, or Dijkstra with zero heuristic."""
    closed = blocked.copy()
    if source in blocked or target in blocked:
        return []
    cost = {source: 0.0}
    parents: dict[Cell, Cell] = {}
    queue = [(0.0, 0.0, source)]
    while queue:
        _, _, cell = heappop(queue)
        if cell in closed:
            continue
        if cell == target:
            path = [target]
            while path[-1] != source:
                path.append(parents[path[-1]])
            return path[::-1]
        closed.add(cell)
        x, y = cell
        for i in range(max(0, x - 1), min(width, x + 2)):
            for j in range(max(0, y - 1), min(height, y + 2)):
                node = (i, j)
                if node in closed:
                    continue
                diagonal = i != x and j != y
                if diagonal and ((i, y) in blocked or (x, j) in blocked):
                    continue
                new_cost = cost[cell] + (_DIAGONAL if diagonal else 1)
                if node in cost and cost[node] <= new_cost:
                    continue
                cost[node] = new_cost
                parents[node] = cell
                dx, dy = abs(target[0] - i), abs(target[1] - j)
                h = 0.0 if dijkstra else max(dx, dy) + (_DIAGONAL - 1) * min(dx, dy)
                heappush(queue, (new_cost + h, h, node))
    return []
