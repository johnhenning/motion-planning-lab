# motion-planning-lab

Geometric planning and trajectory feasibility.

## Initial scope

Test straight-line travel against measured forward clearance. Distances and margin are in metres. Return unknown for missing observations. Assumes the caller already filtered obstacles by footprint width.

## Development

```sh
uv sync --locked
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync pyrefly check
uv run --no-sync pytest -q
uv build --wheel
```

Import `motion_planning_lab` from Python 3.14. See [the executable examples](tests/test_baseline.py).
The [integration project](https://github.com/johnhenning/robotics-lab) coordinates
the stack. Keep the package usable without sibling checkouts. Research use only.

## A* snapshot planning

[View the example](examples/guide/plan_grid.py)

```sh
uv run --locked examples/guide/plan_grid.py
```

Pass `OccupancyGrid.occupied()` from perception-lab or any iterable of
`(x, y, probability)`. Every supplied cell is an obstacle. Set the threshold
upstream. The map and planner must use the same cell side length (`resolution`,
default 0.2 m). Bounds are (left, bottom, right, top), default (0, −2.5, 10, 2.5).
Use `radius` for the circular footprint (0.24 m default) and `margin` for extra
clearance (0.08 m default). Grids above one million cells are rejected.

A* uses octile distance on eight-connected cells and disallows diagonal corner
cutting. It excludes planning cells whose area would violate obstacle clearance.
This can reject narrow feasible passages. The output includes the exact endpoints
and intermediate cell centres. An empty path means no route. Replan on map
changes and check any shortcuts separately. Unknown space is traversable.
This geometric snapshot ignores future motion, controller dynamics and sensor
failures. Use independent short-range checks and dynamic obstacle handling.

### Comparing partially observed surfaces

A single scan can mark the near face of a crate while leaving its far corners
unknown. Compare two paths from the same thresholded observation.

[View the example](examples/guide/compare_paths.py)

```sh
uv run --locked examples/guide/compare_paths.py
```

The experimental planner treats the start as the current sensor position.
For each occupied cell it chooses the dominant axis of the sensor-to-cell
vector (X on ties) and reserves a strip extending away from the sensor.
The assumed depth in metres defaults to 1.0 and can be set to zero for
baseline behavior. The added cells exist only for this planning call.
The caller supplies no simulator geometry or labels.

This heuristic assumes axis-aligned objects and can misjudge oblique surfaces,
stale observations and movers. The extra footprint can close a feasible route.
It can also miss unseen obstacles. Compare route availability alongside
clearance. Keep both paths as hypothetical snapshots when testing with moving
obstacles, since neither checks time of arrival or predicts motion.

## Compare simulated routes

```sh
uv run --locked motion-planning-lab methods
uv run --locked motion-planning-lab compare --methods astar dijkstra rrt-star --seed 17
```

The seed places one opening in each of three walls on a 32 × 20 grid
with 0.2 m cells. Obstacles are already in configuration space. The point
travels from cell (1, 10) to (30, 10). Results include blocked cells and
path vertices in grid indices. Touching an occupied corner is a collision.

A* and Dijkstra search identical eight-connected graphs. The discrete RRT*
variant samples cell centres with a 10% goal bias, steers up to four cells
before rounding and rewires within five cells. It permits other straight-line
headings and has no optimality or success guarantee. Compare route success
first. Failed searches report zero segments and length. Compare lengths only
for successful runs. Segment count describes the returned polyline.

Use `--config options.json` with e.g. `{"gap_cells": 4, "samples": 700}`
to override the defaults. Gap width (1–16 cells) affects all planners.
The sample budget (1–2000 attempts) applies only to RRT*.

## Native warehouse route selection

The C++20 `RoutePlanner` accepts a world-frame position, goal, tracked
objects and a nonnegative position uncertainty margin in metres. Create
one planner per episode. A larger margin increases lateral clearance and
can turn a continue decision into a yield. The planner retains its last
observed static obstruction and supports optional pass memory. It reads
neither the simulator state nor the true actor path.

Include `motion_planning_lab/route.hpp` with `-Iinclude` from the source tree
or `-I"$VIRTUAL_ENV/include"` after installing the wheel in an activated
environment. In Python, import `motion_planning_lab.native.RoutePlanner`.
The Python binding accepts objects with identity, xy, future and moving
fields. The original Python warehouse policy is selectable in robotics-lab.
The A* and RRT* fixtures remain separate planning diagnostics.
