from itertools import pairwise
from random import Random
from typing import Any

import pytest

from motion_planning_lab._rrt import clear, rrt_star
from motion_planning_lab.methods import methods


@pytest.mark.parametrize("seed", [0, 17, 41])
def test_shared_grid(seed: int) -> None:
    astar, dijkstra, tree = trials = [m.run(seed, {}) for m in methods()]
    assert astar["metrics"]["length_m"] == pytest.approx(dijkstra["metrics"]["length_m"])
    for trial in trials:
        assert trial["blocked"] == astar["blocked"]
        assert trial["metrics"]["success"] == 1
        assert trial["path"][0] == [1, 10] and trial["path"][-1] == [30, 10]
        obstacles = {(x, y) for x, y in trial["blocked"]}
        assert all(clear(tuple(a), tuple(b), obstacles) for a, b in pairwise(trial["path"]))
    assert tree == methods()[2].run(seed, {})


def test_line_contacts() -> None:
    assert not clear((0, 0), (2, 2), {(1, 0)})
    assert not clear((2, 2), (0, 0), {(0, 1)})
    assert not clear((0, 1), (4, 2), {(2, 2)})
    assert clear((4, 2), (0, 1), {(1, 2)})
    assert not clear((1, 3), (1, 0), {(1, 1)})


def test_sampling_failure() -> None:
    assert not rrt_star((0, 0), (2, 2), 3, 3, {(1, y) for y in range(3)}, Random(42), 100)
    trial = methods()[2].run(42, {"samples": 1})
    assert trial["metrics"]["success"] == 0 and trial["path"] == []


@pytest.mark.parametrize(
    "config", [{"gap_cells": 0}, {"samples": False}, {"samples": 5000}, {"wrong": 1}]
)
def test_options(config: dict[str, Any]) -> None:
    for m in methods():
        with pytest.raises(ValueError):
            m.run(0, config)
