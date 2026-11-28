"""S_upper (Sec. 3.1), normalised to O(1).

Each road-user group enters as a count and a mean waiting time, the two factors r_upper
charges for it (Sec. 7.1): vehicles q_j, w_j per lane; pedestrians N_m, D_m per served
crossing; cyclists n_bike, d_bike.

Differences from the methodology's vector: n_ped is per served crossing (4 values) so the
policy can tell which phase would serve the waiting pedestrians; the pedestrian and cyclist
waiting times are added; t_cycle is left out, since phases are chosen acyclically and no
phase starts a cycle; n_bike = d_bike = 0 (no cyclists in this network).
"""
import numpy as np

from ..common.encoding import one_hot


def upper_obs(cfg, plan, *, phase_k, g_elapsed, q, w, v, ped_counts, ped_delays, t_ped_elapsed, n_bike, d_bike,
              weights=None):
    parts = [
        one_hot(phase_k),
        [g_elapsed / 60.0],
        np.asarray(q) / 20.0,
        np.asarray(w) / 60.0,
        np.asarray(v) / cfg.v_max,
        [ped_counts.get(c, 0) / 10.0 for c in plan.served_crossings],
        [ped_delays.get(c, 0.0) / 60.0 for c in plan.served_crossings],
        [t_ped_elapsed / 30.0],
        [n_bike / 10.0],
        [d_bike / 60.0],
    ]
    if cfg.preference_conditioned:
        parts.append(weights if weights is not None else [cfg.alpha, cfg.beta, cfg.gamma_bike])
    return np.concatenate([np.asarray(p, np.float32).ravel() for p in parts])


def upper_dim(cfg, plan):
    return (8 + 1 + 3 * len(plan.lane_ids) + 2 * len(plan.served_crossings) + 3
            + (3 if cfg.preference_conditioned else 0))
