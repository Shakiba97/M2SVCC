"""Lower reward (Sec. 7.2), the window-end position target (Sec. 7.3) and the window-end
credit for meters driven without right-of-way (red_distance_credit, README Departures).

Energy models use the same coefficients as the repo's metrics
(environment/single_intersection.py) and the GAMS faster-scale NLP.
"""
import numpy as np


def ice_fuel_rate(v, a):
    """Polynomial ICE fuel rate (M2SVCC Eq. 10); same polynomial as the repo metrics."""
    return (0.2736 + 0.0599 * v + 0.3547 * a - 0.0058 * v ** 2 + 0.0179 * v * a
            + 0.0663 * a ** 2 + 0.0002 * v ** 3 + 0.002 * v ** 2 * a + 0.0245 * v * a ** 2
            - 0.0489 * a ** 3)


def ev_power_kw(v, a):
    """EV traction power P = max(0, F v) (Eq. 8-9), repo coefficients (1266 kg, C_r = 0.006)."""
    return np.maximum(0.0, (1266 * v * a + 1266 * 9.8 * 0.006 * v + 1.3 * v ** 3) / 1000.0)


def standstill_excess(cfg, *, gated, v_next, gap_next, has_lead_next, d_stop_next):
    """Room a CAV standing without right-of-way leaves beyond what a stopped queue needs [m]
    (cfg.w_stand): min(gap past d_0 behind its leader, distance to the line past
    stand_line_gap) - stand_tol, in [0, stand_cap]; 0 when moving, gated or past the line."""
    gap_room = np.where(has_lead_next, np.asarray(gap_next, float) - cfg.d_0, np.inf)
    room = np.minimum(gap_room, np.asarray(d_stop_next, float) - cfg.stand_line_gap)
    excess = np.clip(room - cfg.stand_tol, 0.0, cfg.stand_cap)
    standing = ~np.asarray(gated, bool) & (np.asarray(v_next, float) < cfg.v_stand)
    return np.where(standing, excess, 0.0)


def packed_room(cfg, *, gap, has_lead, d_stop):
    """Metres to the packed position of a queue at a red (>= 0): d_0 behind the leader, or
    stand_line_gap before the stop line, whichever is nearer (cfg.w_close)."""
    gap_room = np.where(has_lead, np.asarray(gap, float) - cfg.d_0, np.inf)
    return np.maximum(0.0, np.minimum(gap_room, np.asarray(d_stop, float) - cfg.stand_line_gap))


def closing_metres(cfg, *, gated, v, dist, room):
    """Metres driven towards the packed position (room at the start of the step) without right-of-way
    and slower than v_close at the start of the step; the rest of the step's metres are not counted."""
    ok = ~np.asarray(gated, bool) & (np.asarray(v, float) < cfg.v_close)
    return np.where(ok, np.minimum(np.maximum(np.asarray(dist, float), 0.0), np.maximum(np.asarray(room, float), 0.0)), 0.0)


def lower_step_reward(cfg, *, is_ev, v, a, dist, gated, a_raw, a_star, gap_next, v_next, has_lead_next,
                      d_stop_next=None, room=None):
    """Per-step lower reward without the window-end terms (Sec. 7.2). Arrays over CAVs.

    The distance term m_t pays only meters driven with right-of-way (gated); with
    red_distance_credit on, the others are paid at the window end, up to the reference's.
    With d_stop_next (distance to the stop line after the step) and w_stand > 0, standing
    without right-of-way short of where a stopped queue needs to be is charged
    (standstill_excess); with room (packed_room at the start of the step) and w_close > 0, the metres
    closing the queue without right-of-way at low speed are paid (closing_metres; README Departures 11).
    """
    dt = cfg.dt
    energy = np.where(is_ev, cfg.w_e * ev_power_kw(v, a) * dt, cfg.w_f * ice_fuel_rate(v, a) * dt)
    distance = np.where(gated, dist, 0.0)
    intervention = cfg.w_s * dt * np.maximum(0.0, a_raw - a_star)
    headway = np.where(has_lead_next,
                       cfg.lambda_safe * np.maximum(0.0, cfg.tau_h * v_next + cfg.d_0 - gap_next) ** 2, 0.0)
    standstill = np.zeros(np.shape(v))
    if cfg.w_stand > 0 and d_stop_next is not None:
        standstill = cfg.w_stand * dt * standstill_excess(cfg, gated=gated, v_next=v_next, gap_next=gap_next,
                                                          has_lead_next=has_lead_next, d_stop_next=d_stop_next)
    closing = np.zeros(np.shape(v))
    if cfg.w_close > 0 and room is not None:
        closing = cfg.w_close * closing_metres(cfg, gated=gated, v=v, dist=dist, room=room)
    halt = np.zeros(np.shape(v))
    if getattr(cfg, "w_halt", 0.0) > 0 and d_stop_next is not None:
        halt = cfg.w_halt * halt_short(cfg, v=v, a_star=a_star, v_next=v_next, gated=gated, gap_next=gap_next,
                                       has_lead_next=has_lead_next, d_stop_next=d_stop_next)
    total = -energy + distance - intervention - headway - standstill + closing - halt
    parts = {"energy": energy, "distance": distance, "intervention": intervention, "headway": headway,
             "standstill": standstill, "closing": closing, "halt": halt}
    return total, parts


def halt_short(cfg, *, v, a_star, v_next, gated, gap_next, has_lead_next, d_stop_next):
    """1 where a CAV came to a halt in this step on its own command with more than cfg.halt_room of
    room left (README Departures 25, cfg.w_halt), else 0. Halt: v >= v_stand at the start, v_next <
    v_stand at the end, and the commanded speed max(0, v + a* dt) < v_stand (a halt SUMO forced on a
    faster command is not the CAV's). Room: bumper gap past d_0 behind the leader; without right-of-way
    also the distance to the line past stand_line_gap (the nearer of the two)."""
    v, v_next = np.asarray(v, float), np.asarray(v_next, float)
    halted = (v >= cfg.v_stand) & (v_next < cfg.v_stand) & (np.maximum(0.0, v + np.asarray(a_star, float) * cfg.dt) < cfg.v_stand)
    gap_room = np.where(has_lead_next, np.asarray(gap_next, float) - cfg.d_0, np.inf)
    line_room = np.where(np.asarray(gated, bool), np.inf, np.asarray(d_stop_next, float) - cfg.stand_line_gap)
    return (halted & (np.minimum(gap_room, line_room) > cfg.halt_room)).astype(float)


def red_distance_credit(red_dist, red_cap):
    """Window-end pay for the meters a CAV drove without right-of-way during the option.

    red_dist: meters it drove while not gated; red_cap: meters the reference controller drove
    while not gated in the same option (world model, planner.compute_targets). Each meter up
    to the cap is paid 1, as a gated meter is; meters past it are paid nothing.

    With m_t alone a meter not driven under red is driven, and paid, after green, so holding
    back pays and the window-end target only bounds it. With this credit holding back pays the
    same meters later (less, after discounting) and rushing past the reference loses them, so
    the best place to be under red is the reference's. One lump at the window end, so when the
    meters are driven inside the option does not matter (no sprint-then-wait).
    """
    return np.minimum(red_dist, np.maximum(red_cap, 0.0))


def window_goal_reward(cfg, *, s_ref, s_ego, gap, v_ego, has_lead):
    """Capped one-sided window-end target (Sec. 7.3).

    target = min(s_ref, s_lead - L_lead - d_0 - tau_h v_ego); with gap the bumper gap,
    s_lead - L_lead = s_ego + gap.
    """
    cap = np.where(has_lead, s_ego + gap - cfg.d_0 - cfg.tau_h * v_ego, np.inf)
    target = np.minimum(s_ref, cap)
    shortfall = np.maximum(0.0, target - s_ego)
    return -cfg.w_g * shortfall ** 2, shortfall


def goal_potential(cfg, *, u_goal, ds_ref, v_ego, tau_win):
    """Phi = -w_g max(0, s_ref - s_ego - v tau_win)^2 (Sec. 7.3, optional shaping)."""
    return np.where(u_goal > 0, -cfg.w_g * np.maximum(0.0, ds_ref - v_ego * tau_win) ** 2, 0.0)
