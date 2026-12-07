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
