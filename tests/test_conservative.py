from math import hypot

import pytest

from motion_planning_lab import astar, conservative_astar


def test_hidden_corner() -> None:
    start, goal = (0.9, 0.0), (9.1, 0.0)
    surface = [(5.9, y * 0.2, 0.73) for y in range(-2, 3)]
    path = conservative_astar(start, goal, iter(surface))
    assert path and path[0] == start and path[-1] == goal

    # The evaluator knows the full crate extent. Both planners see one face only.
    def clearance(route: list[tuple[float, float]]) -> float:
        gaps = []
        for a, b in zip(route, route[1:]):
            for i in range(101):
                x, y = (v + i / 100 * (w - v) for v, w in zip(a, b))
                gaps.append(hypot(max(abs(x - 6.35) - 0.5, 0), max(abs(y) - 0.5, 0)) - 0.24)
        return min(gaps)

    assert clearance(path) > 0.08
    assert clearance(astar(start, goal, surface)) < 0
    assert path == conservative_astar(start, goal, reversed(surface))


@pytest.mark.parametrize("dx,dy", [(1, 0), (-1, 0), (0, 1), (0, -1)])
def test_extrusion_direction_and_depth(dx: int, dy: int) -> None:
    start = (5.1 - 1.2 * dx, -1.2 * dy)
    goal = (5.1 + 0.8 * dx, 0.8 * dy)
    cell = [(5.1, 0.0, 0.8)]
    baseline = astar(start, goal, cell)
    assert baseline
    assert conservative_astar(start, goal, cell, occlusion_depth=0) == baseline
    assert conservative_astar(start, goal, cell, occlusion_depth=0.1)
    assert not conservative_astar(start, goal, cell)


def test_invalid_depth_and_cell() -> None:
    start, goal = (0.9, 0.0), (9.1, 0.0)
    for depth in [-0.01, float("nan"), float("inf")]:
        with pytest.raises(ValueError):
            conservative_astar(start, goal, [], occlusion_depth=depth)
    with pytest.raises(ValueError):
        conservative_astar(start, goal, [(3.1, 0.0, 0.8), (3.3, 0.0, 2.0)])
    with pytest.raises(ValueError):
        conservative_astar(start, goal, [], resolution=0)
