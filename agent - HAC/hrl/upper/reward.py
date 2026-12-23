"""Upper reward terms (Sec. 7.1).

r_upper = -scale [alpha (r_veh + wait) + beta (r_ped + ped_wait) + gamma r_bike
                  + switch_cost 1(phase changed)] - lambda_cbf sum (a_raw - a*)^2
(wait, ped_wait: the car-lane and pedestrian starvation charges, README Departures 10 and 17)
is assembled in upper/decision.py (UpperDecisionMixin._finish_option) from these per-second
terms, integrated over the option in hac_loop.py. By default lambda_cbf = 0 and switch_cost = 0;
a positive switch_cost charges every phase change, like the MPC's f_transit (README Departures).

cfg.upper_delay_charge picks what each step charges (README Departures):
  "new"          new_delay_cost_terms: the delay road users gained in that step, so every lost
                 second is charged once and the episode's sum is the total delay;
  "accumulated"  upper_cost_terms: all the delay they have built up so far (Sec. 7.1 as
                 written), so a lost second is charged again every step until the road user
                 crosses.
"""
import numpy as np


def new_delay_cost_terms(lane_rate, ped_rate, bike_rate=None):
    """Delay gained per second right now, summed: car lanes, crossings, bike lanes.

    lane_rate[j]: delay gained in the last step by the road users before the line on car lane j,
    per second (SUMOEnv.new_delay_rates; a stopped road user adds 1); ped_rate[m]: the same for
    the pedestrians waiting for crossing m (each standing pedestrian adds 1); bike_rate[n]: the
    cyclists on bike lane n (cyclists in a car lane are in that lane's rate).
    """
    veh = float(np.sum(lane_rate))
    ped = float(np.sum(ped_rate))
    bike = float(np.sum(bike_rate)) if bike_rate is not None else 0.0
    return veh, ped, bike


def wait_priority_rate(cfg, n, d):
    """Waiting-time priority per second right now (README Departures 27, the MPC's f_delay): the
    built-up delay of the road users before the line on the car lanes, sum_j n_j d_j (SUMOEnv.lane_stats:
    n_j road users, d_j their mean delay), divided by cfg.wait_priority. 0 when off."""
    if cfg.wait_priority <= 0:
        return 0.0
    return float(np.sum(np.asarray(n, float) * np.asarray(d, float))) / cfg.wait_priority


def wait_cost_rate(cfg, lane, x, wait, n_car_lanes):
    """Starvation charge per second right now (README Departures 10), the longest current wait,
    and per car lane j the longest current wait w_j of its road users before the line within
    control_range (0 for an empty lane). lane[i] indexes plan.road_lane_ids (car lanes first),
    wait[i] is SUMO's getWaitingTime. Charge = sum_j min(wait_slope * max(0, w_j - wait_grace),
    wait_cap), in waiting road users' worth per second."""
    lane, x, wait = np.asarray(lane, int), np.asarray(x, float), np.asarray(wait, float)
    lane_wait = np.zeros(n_car_lanes)
    m = (lane < n_car_lanes) & (x < 0) & (x >= -cfg.control_range)
    if m.any():
        np.maximum.at(lane_wait, lane[m], wait[m])
    charge = np.minimum(cfg.wait_slope * np.maximum(0.0, lane_wait - cfg.wait_grace), cfg.wait_cap)
    return float(charge.sum()), float(lane_wait.max()) if n_car_lanes else 0.0, lane_wait


def ped_wait_cost_rate(cfg, ped_longest, crossings):
    """Pedestrian starvation charge per second right now (README Departures 17): per crossing m in
    crossings (the served ones), min(ped_wait_slope * max(0, W_m - ped_wait_grace), ped_wait_cap),
    W_m the longest current wait of the pedestrians waiting for it (SUMOEnv.pedestrian_stats), in
    waiting pedestrians' worth per second. Returns (charge, max_m W_m)."""
    w = np.array([ped_longest.get(c, 0.0) for c in crossings], float)
    if not len(w):
        return 0.0, 0.0
    charge = np.minimum(cfg.ped_wait_slope * np.maximum(0.0, w - cfg.ped_wait_grace), cfg.ped_wait_cap)
    return float(charge.sum()), float(w.max())


def upper_cost_terms(lane_n, lane_d, ped_n, ped_d, bike_n=None, bike_d=None):
    """Instantaneous sums  sum_j n_j d_j,  sum_m N_m D_m,  sum_n n_n d_n  (Sec. 7.1).

    n_j road users before the line on car lane j, moving or not, d_j their mean delay
    (cfg.upper_delay: time loss by default, or waiting time), so n_j d_j is their total delay;
    N_m pedestrians waiting for crossing m, D_m their mean waiting time; n_n, d_n the same for
    the cyclists on bike lane n (cyclists in a car lane are in that lane's n_j, d_j).
    """
    veh = float(np.sum(np.asarray(lane_n) * np.asarray(lane_d)))
    ped = float(np.sum(np.asarray(ped_n) * np.asarray(ped_d)))
    bike = float(np.sum(np.asarray(bike_n) * np.asarray(bike_d))) if bike_n is not None else 0.0
    return veh, ped, bike


def sample_pref_weights(cfg, n, rng=np.random):
    """n draws of (alpha, beta, gamma) for preference conditioning (README Departures 29), shape (n, 3).
    cfg.pref_sampling "range": alpha ~ U(pref_alpha_range), beta = (1 - alpha) u, gamma = (1 - alpha)(1 - u),
    u ~ U(pref_split_range); "dirichlet": Dirichlet(1, 1, 1). NumPy's global generator (agent_seed)."""
    if cfg.pref_sampling == "dirichlet":
        return rng.dirichlet([1.0, 1.0, 1.0], size=n)
    if cfg.pref_sampling != "range":
        raise ValueError(f"pref_sampling = {cfg.pref_sampling!r}: use 'range' or 'dirichlet'")
    a = rng.uniform(*cfg.pref_alpha_range, size=n)
    u = rng.uniform(*cfg.pref_split_range, size=n)
    return np.stack([a, (1.0 - a) * u, (1.0 - a) * (1.0 - u)], axis=1)


def upper_reward_parts(cfg, *, veh, ped, bike, starv, prio, ped_wait, switch, corr2):
    """r_upper split for preference conditioning: (c, r_fixed) with r = -upper_reward_scale (w . c) + r_fixed
    (upper_reward). c = the three weighted cost terms (vehicles, pedestrians, cyclists); r_fixed = what
    no share scales: the switch cost, the CBF penalty and, with cfg.upper_charges_outside, the car-lane
    (starv) and pedestrian (ped_wait) starvation charges at cfg.upper_charge_weight. Without it the
    charges sit in the alpha and beta shares (before 11 Dec 2026). prio (the waiting-time priority) is
    always in the vehicle share."""
    scale = cfg.upper_reward_scale
    if cfg.upper_charges_outside:
        c = np.array([veh + prio, ped, bike], float)
        fixed = -scale * (cfg.upper_charge_weight * (starv + ped_wait) + switch)
    else:
        c = np.array([veh + starv + prio, ped + ped_wait, bike], float)
        fixed = -scale * switch
    return c, float(fixed - cfg.lambda_cbf * corr2)


def upper_reward(cfg, weights, c, r_fixed):
    return float(-cfg.upper_reward_scale * float(np.dot(np.asarray(weights, float), c)) + r_fixed)
