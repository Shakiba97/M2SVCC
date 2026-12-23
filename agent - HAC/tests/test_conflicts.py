"""rt_conflicts_moving (hrl/env/sumo_env.moving_conflict): the repo's right-turn car-pedestrian rule with the car
moving at >= the minimum speed (12 Dec 2026)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_bike_setup  # noqa: E402,F401  (sys.path setup, as the other tests)
from hrl.env.sumo_env import moving_conflict  # noqa: E402


def test_moving_conflict():
    # a car standing 2 m from a walking pedestrian: a conflict for the repo (2 / 1.3 < 2 s), not for the moving count
    assert not moving_conflict(2.0, 0.0, 1.3, 2.0)
    assert moving_conflict(2.0, 0.0, 1.3, 0.0)          # threshold 0 = the repo's rule
    # a car passing at 4 m/s within 5 m: counted
    assert moving_conflict(4.5, 4.0, 1.2, 2.0)
    # 5 m or more: never
    assert not moving_conflict(5.0, 6.0, 1.2, 2.0)
    # slow car far enough that distance / speed >= 2 s: not counted
    assert not moving_conflict(4.9, 2.0, 0.0, 2.0)      # 4.9 / 2.0 = 2.45 s
    assert moving_conflict(3.9, 2.0, 0.0, 2.0)          # 3.9 / 2.0 = 1.95 s


if __name__ == "__main__":
    test_moving_conflict()
    print("ok")
