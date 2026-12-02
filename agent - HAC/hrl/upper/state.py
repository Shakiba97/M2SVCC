"""S_upper (Sec. 3.1), normalised to O(1).

Each road-user group enters as a count and a mean delay, the two factors r_upper charges
for it (Sec. 7.1): per car lane n_j road users before the line and d_j their mean delay (time
loss by default), plus q_j halting and v_j mean speed; pedestrians N_m, D_m per served
crossing; per bike lane q_n, n_n, d_n. n_j shows road users that are still moving, so a lane
with a platoon approaching differs from an empty one. Cyclists riding in a car lane are
counted in that lane's numbers, as SUMO reports them.

Differences from the methodology's vector: n_ped is per served crossing so the policy can
tell which phase would serve the waiting pedestrians; the pedestrian and cyclist waiting
times are added; cyclists are per bike lane instead of one n_bike; t_cycle is left out,
since phases are chosen acyclically and no phase starts a cycle. With upper_state_lane_wait,
each car lane's longest current wait is appended (README Departures 10).
"""
import numpy as np

from ..common.encoding import one_hot


def upper_obs(cfg, plan, *, phase_k, g_elapsed, q, n, d, v, ped_counts, ped_delays, t_ped_elapsed, bike_q,
              bike_n, bike_d, weights=None, lane_wait=None):
    parts = [
        one_hot(phase_k, plan.n_phases),
        [g_elapsed / 60.0],
        np.asarray(q) / 20.0,
        np.asarray(n) / 20.0,
        np.asarray(d) / 60.0,
        np.asarray(v) / cfg.v_max,
        [ped_counts.get(c, 0) / 10.0 for c in plan.served_crossings],
        [ped_delays.get(c, 0.0) / 60.0 for c in plan.served_crossings],
        [t_ped_elapsed / 30.0],
        np.asarray(bike_q) / 10.0,
        np.asarray(bike_n) / 10.0,
        np.asarray(bike_d) / 60.0,
    ]
    if cfg.upper_state_lane_wait:     # each car lane's longest current wait (README Departures 10)
        w = np.zeros(len(plan.lane_ids)) if lane_wait is None else np.asarray(lane_wait, float)
        parts.append(np.minimum(w / 300.0, 3.0))
    if cfg.preference_conditioned:
        parts.append(weights if weights is not None else [cfg.alpha, cfg.beta, cfg.gamma_bike])
    return np.concatenate([np.asarray(p, np.float32).ravel() for p in parts])


def upper_dim(cfg, plan):
    return (plan.n_phases + 1 + 4 * len(plan.lane_ids) + 2 * len(plan.served_crossings) + 1
            + 3 * len(plan.bike_lane_ids) + (3 if cfg.preference_conditioned else 0)
            + (len(plan.lane_ids) if cfg.upper_state_lane_wait else 0))
