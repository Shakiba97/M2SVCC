"""Upper reward terms (Sec. 7.1).

r_upper = -scale [alpha r_veh + beta r_ped + gamma r_bike + switch_cost 1(phase changed)]
          - lambda_cbf sum (a_raw - a*)^2
is assembled in upper/decision.py (UpperDecisionMixin._finish_option) from these sums,
accumulated over the option in hac_loop.py. By default lambda_cbf = 0 and every phase change
costs switch_cost, like the MPC's f_transit (README Departures).
"""
import numpy as np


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
