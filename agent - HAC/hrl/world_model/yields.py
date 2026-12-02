"""Pedestrian yield points of the lane rollout (Sec. 4.3).

One rule, used by the planner at inference (planner.py) and by the B_model windows of residual
training (data.py), so the residuals learn their correction on top of the same virtual stops
the rollout applies when it plans.
"""
import numpy as np

from .rollout import BIG


def _green(state, link):
    return link < len(state) and state[link] in "Gg"


def yield_points(plan, links, states, ped_counts):
    """Virtual stop at the conflict crossing for permitted turns while pedestrians use it.

    A road user whose signal link turns onto the exit leg of crossing c, with pedestrians waiting
    for c at the start (ped_counts[c] > 0), stops at the end of its junction lane
    (plan.link_via_length) at every step in which c shows walk and its own link is green.
    Pedestrians who arrive later or finish crossing are not predicted.

    links: signal link of each road user, any shape (-1: none, or past the line at the start);
    states: SUMO state string in force at each of the T steps; ped_counts: {crossing: N_m}.
    Returns ya [T, *links.shape] (bool, yield active) and yx [*links.shape] (yield position [m]).
    """
    ya = np.zeros((len(states),) + links.shape, bool)
    yx = np.full(links.shape, BIG, np.float32)
    for pos, lk in np.ndenumerate(links):
        lk = int(lk)
        c = plan.link_conflict_crossing.get(lk) if lk >= 0 else None
        if c is None or ped_counts.get(c, 0) == 0:
            continue
        yx[pos] = plan.link_via_length.get(lk, 0.0)
        cl = plan.crossing_link[c]
        ya[(slice(None),) + pos] = [_green(s, cl) and _green(s, lk) for s in states]
    return ya, yx
