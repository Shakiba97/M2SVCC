"""Reference driver of the CAVs for lower_action_range "residual" (README Departures 22).

The world model's CAV reference controller (world_model/rollout.py step: IDM car following plus
GLOSA towards the predicted green start) applied to the measured state of the controlled CAVs, in
NumPy. The lower SAC then outputs only a correction delta, a_raw = a_ref + delta, and the CBF
filters a_raw as before. The reference is the minimum of the terms that apply:
  * IDM behind the real leader (bumper gap, leader speed; free road without one);
  * GLOSA while the CAV's light is predicted to turn green later in the plan (t_to_green > 0):
    the speed that reaches s0 before the line just as it turns green, approached with glosa_tau;
  * otherwise, while the red barrier is active (red_active: red, or a yellow the CAV can stop for),
    IDM behind the stop line, its virtual leader placed so that the CAV comes to rest d_s before
    the line, where the CBF and SUMO stop it (gap = d_stop - d_s + s0). As in the world model,
    this "wall" is off while GLOSA handles the line; the CBF's red barrier still keeps every
    red-active CAV able to stop before it.
"""
import numpy as np


def idm_accel(cfg, v, gap, v_lead, has_lead):
    """IDM acceleration (the world model's _idm, same parameters); free road where has_lead is False."""
    s_star = cfg.idm_s0 + np.maximum(0.0, v * cfg.idm_T + v * (v - v_lead) / (2 * np.sqrt(cfg.a_max * cfg.idm_b_comf)))
    inter = np.where(has_lead, (s_star / np.maximum(gap, 0.1)) ** 2, 0.0)
    return cfg.a_max * (1 - (np.maximum(v, 0.0) / cfg.idm_v0) ** cfg.idm_delta - inter)


def reference_accel(cfg, *, v, d_stop, has_lead, gap, v_lead, red_active, t_to_green):
    """a_ref [m/s^2] per CAV, clipped to [a_min, a_max]. t_to_green: seconds until the CAV's link
    is predicted to turn green (nan, or <= 0, when there is no such prediction or it is green)."""
    v, d_stop = np.asarray(v, float), np.asarray(d_stop, float)
    has_lead = np.asarray(has_lead, bool)
    a = idm_accel(cfg, v, np.asarray(gap, float), np.asarray(v_lead, float), has_lead)
    red = np.asarray(red_active, bool) & (d_stop > 0)
    t = np.asarray(t_to_green, float)
    glosa = np.isfinite(t) & (t > 0) & (d_stop > 0)
    # As in the world model (rollout.step): while GLOSA is active it handles the stop line, so the
    # stop line's IDM "wall" applies only to red-active CAVs without a predicted green in the plan.
    wall = red & ~glosa
    if wall.any():
        a_line = idm_accel(cfg, v, d_stop - cfg.d_s + cfg.idm_s0, np.zeros_like(v), np.ones_like(v, bool))
        a = np.where(wall, np.minimum(a, a_line), a)
    if glosa.any():
        d = np.maximum(d_stop - cfg.idm_s0, 0.0)
        v_tgt = np.minimum(d / np.maximum(np.where(glosa, t, 1.0), cfg.dt), cfg.idm_v0)
        a = np.where(glosa, np.minimum(a, (v_tgt - v) / cfg.glosa_tau), a)
    if cfg.ref_restart_gap > 0:
        # Start-up threshold: a stopped CAV does not move off for less than ref_restart_gap of room
        # (behind its leader past s0, or to its red stop position), as drivers do. Without it IDM
        # creeps the last centimetres and follows every small move of the car ahead, its speed
        # crossing SUMO's 0.1 m/s halt line again and again (pilot of 5 Dec: 1.6 such halts per car).
        room = np.where(has_lead, np.asarray(gap, float) - cfg.idm_s0, np.inf)
        room = np.where(red, np.minimum(room, d_stop - cfg.d_s), room)
        hold = (v < cfg.v_stand) & (room < cfg.ref_restart_gap)
        a = np.where(hold, np.minimum(a, 0.0), a)
    return np.clip(a, cfg.a_min, cfg.a_max)
