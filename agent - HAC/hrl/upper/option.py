"""One upper decision ("option", Options Framework).

    decision -> [clearance of the current phase, only if the phase changes]
             -> [head start of the new phase, LPI / delayed_turn only] -> 5 s phase-pure window

The clearance and head start depend on the scenario (upper/signal_plan.py). The option
carries what the upper transition needs (S_upper, mask, accumulated costs, CBF corrections)
and the window-end targets s_ref given to the CAVs.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Option:
    k: int
    schedule: list
    n_clear: int
    s_upper: np.ndarray
    mask: np.ndarray
    ptr: int = 0
    veh_int: float = 0.0
    ped_int: float = 0.0
    bike_int: float = 0.0
    wait_int: float = 0.0    # starvation charge (cfg.wait_slope) integrated over the option
    prio_int: float = 0.0    # waiting-time priority (cfg.wait_priority, README Departures 27) over the option
    ped_wait_int: float = 0.0  # pedestrian starvation charge (cfg.ped_wait_slope) integrated over the option
    corr2: float = 0.0
    targets: dict = field(default_factory=dict)
    # Window-end credit for meters driven without right-of-way (lower/reward.py
    # red_distance_credit): the reference's meters (cap) and the CAV's own, per CAV.
    red_caps: dict = field(default_factory=dict)
    red_dist: dict = field(default_factory=dict)
    # Per CAV, when its link is predicted to turn green, s from the option's start (planner.compute_targets);
    # the reference driver's GLOSA term (lower_action_range "residual", README Departures 22).
    green_at: dict = field(default_factory=dict)
    # How the phase was chosen ("policy", "random", "forced", or a teacher's "mpc" / "noise" /
    # "fallback") and the teacher's own choice (-1 if none); recorded with the upper transition.
    source: str = "policy"
    teacher_k: int = -1

    @property
    def done(self):
        return self.ptr >= len(self.schedule)

    def duration(self, dt):
        return len(self.schedule) * dt
