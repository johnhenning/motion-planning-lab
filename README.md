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

Import `motion_planning_lab` from Python 3.12. See [the executable examples](tests/test_baseline.py).
The [integration project](https://github.com/johnhenning/robotics-lab) coordinates
the stack. Keep the package usable without sibling checkouts. Research use only.

## A* snapshot planning

```python
from motion_planning_lab import astar

# Occupied square cell centres in metres, with probabilities from a thresholded map.
path = astar((0.9, 0.0), (9.1, 0.0), [(5.1, 0.0, 0.95)], margin=0.1)
assert path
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

```python
from motion_planning_lab import astar, conservative_astar

cells = [(5.9, y * 0.2, 0.73) for y in range(-2, 3)]
start, goal = (0.9, 0.0), (9.1, 0.0)
baseline = astar(start, goal, cells)
candidate = conservative_astar(start, goal, cells, occlusion_depth=1.0)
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
