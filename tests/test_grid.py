from math import dist, hypot

import pytest

from motion_planning_lab import astar
from motion_planning_lab.grid import _search


def test_unobstructed_and_exact_endpoints() -> None:
    a, b = (0.9, 0.0), (9.1, 0.0)
    path = astar(a, b, [])
    assert path[0] == a and path[-1] == b
    assert sum(dist(i, j) for i, j in zip(path, path[1:])) == pytest.approx(8.2)
    assert astar(a, a, []) == [a]
    assert astar(a, (0.95, 0.05), []) == [a, (0.95, 0.05)]


def test_diagonals_require_free_neighbors() -> None:
    assert _search((0, 0), (1, 1), 2, 2, {(0, 1), (1, 0)}) == []
    assert _search((0, 0), (1, 1), 2, 2, {(0, 1)}) == [(0, 0), (1, 0), (1, 1)]
    assert _search((0, 0), (1, 1), 2, 2, set()) == [(0, 0), (1, 1)]


def test_footprint_and_margin() -> None:
    a, b = (0.84, -0.09), (9.17, 0.07)
    barrier = [(5.1, i * 0.2, 0.8) for i in range(-12, 13) if abs(i) >= 4]
    path = astar(a, b, barrier)
    assert path
    assert astar(a, b, barrier, margin=0.6) == []
    obstacle = [(5.1, i * 0.2, 0.8) for i in range(-4, 5)]
    route = astar(a, b, obstacle)
    assert route and route == astar(a, b, reversed(obstacle))
    for p, q in zip(route, route[1:]):
        for i in range(11):
            x, y = (v + (w - v) * i / 10 for v, w in zip(p, q))
            assert hypot(max(0, abs(x - 5.1) - 0.1), max(0, abs(y) - 0.9)) > 0.32


def test_invalid_and_blocked() -> None:
    a, b = (1.0, 0.0), (9.0, 0.0)
    assert astar(a, b, [(1.0, 0.0, 0.99)]) == []
    assert astar(a, b, [(9.0, 0.0, 0.99)]) == []
    assert astar(a, (9.0, 2.4), []) == []
    with pytest.raises(ValueError):
        astar(a, b, [(1.0, 0.0, float("nan"))])
    with pytest.raises(ValueError):
        astar(a, b, [], radius=-1)
    with pytest.raises(ValueError):
        astar(a, b, [], resolution=0.00001)
