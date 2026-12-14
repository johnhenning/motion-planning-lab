"""One-dimensional route checks on filtered sensor returns."""

from math import isfinite


def blocked(clearance: float | None, distance: float, margin: float) -> bool | None:
    for v in (distance, margin):
        if not isfinite(v) or v < 0:
            raise ValueError("Invalid route")
    if clearance is None:
        return None
    if not isfinite(clearance) or clearance < 0:
        raise ValueError("Invalid clearance")
    return distance + margin >= clearance
