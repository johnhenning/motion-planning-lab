import pytest

from motion_planning_lab import blocked


def test_margin() -> None:
    assert blocked(2.0, 1.5, 0.5)
    assert not blocked(3.0, 1.5, 0.5)
    assert blocked(None, 1.0, 0.5) is None
    with pytest.raises(ValueError):
        blocked(-1.0, 1.0, 0.5)
