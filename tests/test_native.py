from dataclasses import dataclass

import pytest

from motion_planning_lab.native import RoutePlanner

type XY = tuple[float, float]


@dataclass
class Target:
    identity: int
    xy: XY
    future: tuple[XY, ...] = ()
    moving: bool = False


def test_belief_changes_the_route() -> None:
    planner = RoutePlanner()
    scene = [Target(7, (1, 0.75), (), True)]
    assert planner.plan((0, 0), (9, 0), scene, 0.01).decision == "continue"
    route = planner.plan((0, 0), (9, 0), scene, 0.1)
    assert (route.decision, route.hazard, route.waypoint) == ("yield", 7, (0, 0))
    assert planner.plan((9, 0), (9, 0), scene, 0.1).decision == "arrived"


def test_dynamic_forecast_and_pass_memory() -> None:
    planner = RoutePlanner(pass_memory=True)
    box = Target(1, (2, 0), ((2, 0),))
    assert planner.plan((0, 0), (9, 0), [box], 0.04).waypoint == pytest.approx((0.58, 1.27))
    assert planner.plan((2, 0), (9, 0), [], 0.04).waypoint == (9, 1.27)
    assert planner.plan((4, 0), (9, 0), [], 0.04).decision == "continue"
    crossing = Target(2, (5, 2), ((5, 0),), True)
    assert planner.plan((4, 0), (9, 0), [crossing], 0.04).hazard == 2
    assert planner.plan((4, 0), (0, 0), [], 0.04).decision == "detour"


def test_invalid_evidence_cannot_update_memory() -> None:
    planner = RoutePlanner()
    for bad in (float("nan"), -1.0, float("inf")):
        with pytest.raises(ValueError):
            planner.plan((1, 0), (9, 0), [], bad)
    with pytest.raises(ValueError):
        planner.plan(
            (1, 0), (9, 0), [Target(7, (2, 0), ((2, 0),)), Target(2, (float("nan"), 1))], 0
        )
    assert planner.box is None
