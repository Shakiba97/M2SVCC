"""S_lower (Sec. 3.3), normalised to O(1).

Addition to the methodology's vector, needed because a phase change inserts a clearance
(and, for LPI / delayed_turn, a head start) before the phase-pure window (see README):
g_next (ego link green in the selected phase k). The clearance time left needs no feature of
its own: every option ends with the 5 s window, so it is max(0, tau_win - window). g_lane is
the ego link's actual right-of-way now, which is what gates the distance term m_t.

The phase one-hot has n_phases entries (8 Concurrent, 9 Exclusive), so the size is
lower_dim(n_phases) = 11 + n_phases. tau_win is divided by the longest option (tau_norm).
"""
import numpy as np

from ..common.encoding import one_hot


def lower_dim(n_phases, residual=False):
    """residual (lower_action_range "residual", README Departures 22): one more input, the
    reference driver's acceleration a_ref / a_max, which the policy's correction is added to."""
    return 11 + n_phases + int(residual)


def lower_obs(cfg, *, n_phases, tau_norm, d_stop, v, gap, has_lead, v_lead, a_lead, phase_k, tau_win, g_lane,
              u_goal, ds_ref, is_ev, g_next, a_ref=None):
    n, P = len(v), n_phases
    out = np.zeros((n, lower_dim(P, a_ref is not None)), np.float32)
    if n == 0:
        return out
    gap_c = np.where(has_lead, np.minimum(gap, cfg.control_range), cfg.control_range)
    out[:, 0] = np.clip(d_stop, -cfg.L_exit, cfg.control_range) / 100.0
    out[:, 1] = v / cfg.v_max
    out[:, 2] = gap_c / 100.0
    out[:, 3] = np.where(has_lead, v_lead, cfg.v_max) / cfg.v_max
    out[:, 4] = np.where(has_lead, np.clip(a_lead, -cfg.b_max, cfg.a_max), 0.0) / cfg.a_max
    out[:, 5:5 + P] = one_hot(phase_k, P)
    out[:, 5 + P] = tau_win / tau_norm
    out[:, 6 + P] = g_lane
    out[:, 7 + P] = u_goal
    out[:, 8 + P] = np.clip(ds_ref, -100, 100) / 50.0
    out[:, 9 + P] = np.where(is_ev, 0.0, 1.0)            # delta_ego: 0 = EV, 1 = ICE
    out[:, 10 + P] = g_next
    if a_ref is not None:
        out[:, 11 + P] = np.clip(a_ref, cfg.a_min, cfg.a_max) / cfg.a_max
    return out
