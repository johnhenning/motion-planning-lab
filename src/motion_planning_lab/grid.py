"""Planar A* on an inflated snapshot of occupied square cells."""

from collections.abc import Iterable
from heapq import heappop, heappush
from math import ceil, floor, hypot, isfinite, sqrt

Point = tuple[float, float]
Cell = tuple[int, int]
_DIAGONAL = sqrt(2)


def _search(source: Cell, target: Cell, width: int, height: int, blocked: set[Cell]) -> list[Cell]:
    """Eight-connected A* with consistent octile heuristic."""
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
                h = max(dx, dy) + (_DIAGONAL - 1) * min(dx, dy)
                heappush(queue, (new_cost + h, h, node))
    return []


def astar(
    start: Point,
    goal: Point,
    occupied: Iterable[tuple[float, float, float]],
    *,
    radius: float = 0.24,
    margin: float = 0.08,
    bounds: tuple[float, float, float, float] = (0.0, -2.5, 10.0, 2.5),
    resolution: float = 0.2,
) -> list[Point]:
    """Return exact endpoints and intermediate centres, or [] if no route exists."""
    left, bottom, right, top = bounds
    if (
        not all(map(isfinite, (*start, *goal, *bounds, radius, margin, resolution)))
        or radius < 0
        or margin < 0
        or resolution <= 0
        or left >= right
        or bottom >= top
    ):
        raise ValueError("Invalid planning geometry")
    padding = radius + margin
    if any(
        not (left + padding < x < right - padding and bottom + padding < y < top - padding)
        for x, y in (start, goal)
    ):
        return []
    width = ceil((right - left) / resolution)
    height = ceil((top - bottom) / resolution)
    if width * height > 1_000_000:
        raise ValueError("Grid exceeds one million cells")

    def index(x: float, y: float) -> Cell:
        return floor((x - left) / resolution), floor((y - bottom) / resolution)

    def center(i: int, j: int) -> Point:
        return left + (i + 0.5) * resolution, bottom + (j + 0.5) * resolution

    blocked: set[Cell] = set()
    for i in range(width):
        x, _ = center(i, 0)
        if not left + padding < x < right - padding:
            blocked.update((i, j) for j in range(height))
    for j in range(height):
        _, y = center(0, j)
        if not bottom + padding < y < top - padding:
            blocked.update((i, j) for i in range(width))

    # Occupied and planning cells have equal side length but may be offset.
    # Reject a planning cell if any part of it violates obstacle clearance.
    span = ceil(padding / resolution) + 2
    for x, y, p in occupied:
        if not (isfinite(x) and isfinite(y) and 0 <= p <= 1):
            raise ValueError("Invalid occupied cell")
        u, v = index(x, y)
        for i in range(max(0, u - span), min(width, u + span + 1)):
            dx = max(0.0, abs(left + (i + 0.5) * resolution - x) - resolution)
            if dx > padding:
                continue
            for j in range(max(0, v - span), min(height, v + span + 1)):
                dy = max(0.0, abs(bottom + (j + 0.5) * resolution - y) - resolution)
                if hypot(dx, dy) <= padding:
                    blocked.add((i, j))

    path = _search(index(*start), index(*goal), width, height, blocked)
    if not path:
        return []
    if start == goal:
        return [start]
    return [start, *(center(*cell) for cell in path[1:-1]), goal]


def conservative_astar(
    start: Point,
    goal: Point,
    occupied: Iterable[tuple[float, float, float]],
    *,
    radius: float = 0.24,
    margin: float = 0.08,
    bounds: tuple[float, float, float, float] = (0.0, -2.5, 10.0, 2.5),
    resolution: float = 0.2,
    occlusion_depth: float = 1.0,
) -> list[Point]:
    """Reserve possible hidden volume behind each return, then plan on the expanded grid."""
    if not isfinite(occlusion_depth) or occlusion_depth < 0:
        raise ValueError("Invalid occlusion depth")

    def expanded() -> Iterable[tuple[float, float, float]]:
        # Limit work to the useful depth of the bounded planning area.
        left, bottom, right, top = bounds
        depth = min(occlusion_depth, max(right - left, top - bottom))
        steps = ceil(depth / resolution)
        seen: set[Point] = set()
        for x, y, p in occupied:
            yield x, y, p
            dx, dy = x - start[0], y - start[1]
            # Estimate the normal of a visible axis-aligned surface from the
            # dominant component of its bearing. Extrude away from the sensor.
            if abs(dx) >= abs(dy):
                nx, ny = (1 if dx >= 0 else -1), 0
            else:
                nx, ny = 0, (1 if dy >= 0 else -1)
            for k in range(1, steps + 1):
                offset = min(k * resolution, depth)
                point = x + nx * offset, y + ny * offset
                if point not in seen:
                    seen.add(point)
                    yield *point, p

    return astar(
        start, goal, expanded(), radius=radius, margin=margin, bounds=bounds, resolution=resolution
    )
