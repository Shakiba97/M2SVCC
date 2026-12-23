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
each car lane's longest current wait is appended (README Departures 10); with
upper_state_ped_wait, each served crossing's longest current pedestrian wait (Departures 17).
"""
import numpy as np

from ..common.encoding import one_hot


PHASE_DEMAND_FEATURES = 5


def phase_green_links(plan):
    """[P, n_links] bool: phase k gives link l green (G or g). Links green in every phase (the cyclists'
    right turns) are left out: they tell the phases nothing apart."""
    G = np.array([[c in "Gg" for c in s.ljust(plan.n_links, "r")] for s in plan.green_states[:plan.n_phases]])
    G[:, G.all(0)] = False
    return G


def phase_demand(cfg, plan, *, link, v, bike, ped_counts, lane_wait=None, ped_wait=None, extra_bikes=()):
    """Per phase k (README Departures 24): the road users phase k would release now. Arrays over the
    road users before a stop line: link (their signal link, -1 if none), v, bike (cyclist). Returns
    [P, 5]: cars halting (v < 0.1), cars moving, cyclists halting, pedestrians waiting at its crossings
    (ped_counts), and the longest current wait of its car lanes (lane_wait, plan.A) and crossings
    (ped_wait, plan.B). extra_bikes: (second-stage link, speed) of the cyclists waiting inside the
    junction (cfg.count_junction_cyclists), counted as halting cyclists of that link."""
    G = phase_green_links(plan)
    P, NL = G.shape
    link, v, bike = np.asarray(link, np.int64), np.asarray(v, float), np.asarray(bike, bool)
    ok = (link >= 0) & (link < NL)
    out = np.zeros((P, PHASE_DEMAND_FEATURES))
    for col, sel in enumerate((ok & ~bike & (v < 0.1), ok & ~bike & (v >= 0.1), ok & bike & (v < 0.1))):
        out[:, col] = G @ np.bincount(link[sel], minlength=NL)[:NL]
    for l, vb in extra_bikes:
        if 0 <= l < NL and vb < 0.1:
            out[:, 2] += G[:, l]
    pc = np.array([ped_counts.get(c, 0) for c in plan.crossing_ids], float)
    out[:, 3] = plan.B @ pc
    lw = np.zeros(len(plan.lane_ids)) if lane_wait is None else np.asarray(lane_wait, float)
    pw = np.array([(ped_wait or {}).get(c, 0.0) for c in plan.crossing_ids], float)
    for k in range(P):
        out[k, 4] = max([0.0] + list(lw[plan.A[k] > 0]) + list(pw[plan.B[k] > 0]))
    return out


def upper_obs(cfg, plan, *, phase_k, g_elapsed, q, n, d, v, ped_counts, ped_delays, t_ped_elapsed, bike_q,
              bike_n, bike_d, weights=None, lane_wait=None, ped_wait=None, phase_dem=None):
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
    if cfg.upper_state_ped_wait:      # each served crossing's longest current wait (README Departures 17)
        pw = ped_wait or {}
        parts.append(np.minimum(np.array([pw.get(c, 0.0) for c in plan.served_crossings], float) / 300.0, 3.0))
    if cfg.upper_state_phase_demand:  # per-phase sums (README Departures 24); zeros if not given
        pdm = np.zeros((plan.n_phases, PHASE_DEMAND_FEATURES)) if phase_dem is None else np.asarray(phase_dem, float)
        parts.append(np.concatenate([pdm[:, :2] / 20.0, pdm[:, 2:4] / 10.0, np.minimum(pdm[:, 4:5] / 300.0, 3.0)], 1))
    if cfg.upper_state_wait_sum:      # each car lane's built-up delay n_j d_j (README Departures 27)
        parts.append(np.minimum(np.asarray(n, float) * np.asarray(d, float) / 600.0, 5.0))
    if cfg.preference_conditioned:
        parts.append(weights if weights is not None else [cfg.alpha, cfg.beta, cfg.gamma_bike])
    return np.concatenate([np.asarray(p, np.float32).ravel() for p in parts])


def upper_dim(cfg, plan):
    return (plan.n_phases + 1 + 4 * len(plan.lane_ids) + 2 * len(plan.served_crossings) + 1
            + 3 * len(plan.bike_lane_ids) + (3 if cfg.preference_conditioned else 0)
            + (len(plan.lane_ids) if cfg.upper_state_lane_wait else 0)
            + (len(plan.served_crossings) if cfg.upper_state_ped_wait else 0)
            + (PHASE_DEMAND_FEATURES * plan.n_phases if cfg.upper_state_phase_demand else 0)
            + (len(plan.lane_ids) if cfg.upper_state_wait_sum else 0))
