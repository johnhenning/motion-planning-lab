"""Compare geometric planners on one seeded, pre-inflated occupancy grid."""

from functools import partial
from itertools import pairwise
from math import dist
from random import Random
from typing import Any

from robolab_methods import Method, serve

from ._rrt import clear, rrt_star
from ._search import search


def _trial(planner: str, seed: int, config: dict[str, Any]) -> dict[str, Any]:
    if config.keys() - {"samples", "gap_cells"}:
        raise ValueError("Expected samples and gap_cells only")
    samples = config.get("samples", 700)
    gap = config.get("gap_cells", 4)
    if type(samples) is not int or not 1 <= samples <= 2000:
        raise ValueError("Expected integer samples in [1, 2000]")
    if type(gap) is not int or not 1 <= gap <= 16:
        raise ValueError("Expected integer gap_cells in [1, 16]")

    width, height = 32, 20
    start, goal = (1, 10), (30, 10)
    rng = Random(seed)
    blocked = set()
    for x in (8, 16, 24):
        opening = rng.randrange(height - gap + 1)
        blocked.update((x, y) for y in range(height) if not opening <= y < opening + gap)

    if planner == "rrt-star":
        path = rrt_star(start, goal, width, height, blocked, rng, samples)
    else:
        path = search(start, goal, width, height, blocked, dijkstra=planner == "dijkstra")
    if path and (
        path[0] != start
        or path[-1] != goal
        or any(not clear(a, b, blocked) for a, b in pairwise(path))
    ):
        raise RuntimeError("Planner returned an invalid path")
    return {
        "metrics": {
            "success": int(bool(path)),
            "length_m": 0.2 * sum(dist(a, b) for a, b in pairwise(path)),
            "segments": max(0, len(path) - 1),
        },
        "blocked": [list(cell) for cell in sorted(blocked)],
        "path": [list(cell) for cell in path],
    }


def methods() -> list[Method]:
    return [
        Method("astar", "Eight-connected grid with octile heuristic", partial(_trial, "astar")),
        Method("dijkstra", "Uniform-cost search on the same grid", partial(_trial, "dijkstra")),
        Method("rrt-star", "Discrete RRT* with local rewiring", partial(_trial, "rrt-star")),
    ]


def main() -> None:
    serve("motion-planning-lab", methods())
