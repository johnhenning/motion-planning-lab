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
