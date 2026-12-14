from collections.abc import Iterable
from typing import Protocol

type Point = tuple[float, float]

class Observation(Protocol):
    identity: int
    xy: Point
    future: tuple[Point, ...]
    moving: bool

class Route:
    @property
    def decision(self) -> str: ...
    @property
    def waypoint(self) -> Point: ...
    @property
    def hazard(self) -> int | None: ...

class RoutePlanner:
    def __init__(self, pass_memory: bool = False) -> None: ...
    @property
    def box(self) -> Point | None: ...
    def plan(
        self, xy: Point, goal: Point, objects: Iterable[Observation], margin: float
    ) -> Route: ...
