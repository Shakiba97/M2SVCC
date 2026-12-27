"""Discrete-time CBF-QP safety filter (Sec. 5), vectorised over CAVs.

For a scalar acceleration the QP  argmin ||a - a_raw||^2  s.t. barrier conditions
reduces to clipping a_raw between a lower and an upper bound (Sec. 5.1).

Conventions: distances in metres, gap = bumper-to-bumper distance to the leader,
d_stop = distance from the front bumper to the stop line (> 0 before the line).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class CBFParams:
    dt: float = 0.5
    gamma_c: float = 0.5
    b_max: float = 5.0
    d_s: float = 1.0
    tau_h: float = 1.0
    d_0: float = 2.0
    a_max: float = 3.0
    a_min: float = -5.0
    v_max: float = 13.0
    red_linear_approx: bool = False
    use_stop_backstop: bool = True
    a_lead_conservative: bool = False
    # Safety-proof variants (docs/safety_section_fixed.tex, README Departure 35); off = as trained.
    stop_lead_worst_case: bool = False
    commit_rule: str = "h_red"

    @classmethod
    def from_config(cls, cfg):
        rule = getattr(cfg, "commit_rule", "h_red")
        if rule not in ("h_red", "stop_point"):
            raise ValueError(f"commit_rule must be 'h_red' or 'stop_point', not {rule!r}")
        return cls(dt=cfg.dt, gamma_c=cfg.gamma_c, b_max=cfg.b_max, d_s=cfg.d_s, tau_h=cfg.tau_h,
                   d_0=cfg.d_0, a_max=cfg.a_max, a_min=cfg.a_min, v_max=cfg.v_max,
                   red_linear_approx=cfg.red_linear_approx, use_stop_backstop=cfg.use_stop_backstop,
                   a_lead_conservative=cfg.a_lead_conservative,
                   stop_lead_worst_case=getattr(cfg, "stop_lead_worst_case", False), commit_rule=rule)


def h_red(d_stop, v, p):
    return d_stop - v ** 2 / (2 * p.b_max) - p.d_s


def h_green(gap, v, p):
    return gap - p.tau_h * v - p.d_0


def h_stop(gap, v, v_lead, p):
    return gap + (v_lead ** 2 - v ** 2) / (2 * p.b_max) - p.d_0


def t_min(v, p):
    """Smallest one-step advance of the stopping point p + v^2/2b_max (proof Lemma 1). The CAVs are
    commanded by speed (setSpeed(v + a dt), ballistic), so the hardest braking is
    max(-b_max, -v/dt): a CAV slower than b_max dt that must stop rolls v dt/2, more than v^2/2b_max.
    0 <= t_min <= eps = b_max dt^2 / 8."""
    v = np.asarray(v, dtype=float)
    bdt = p.b_max * p.dt
    return np.where(v < bdt, 0.5 * v * p.dt * (1.0 - v / bdt), 0.0)


def floor_stop_distance(v, p):
    """Distance a speed-commanded CAV needs to come to rest braking as hard as it can: whole steps at
    b_max, then one step from the speed r left to zero (proof Def. 1, the actuated stopping point)."""
    v = np.asarray(v, dtype=float)
    bdt = p.b_max * p.dt
    r = v - np.floor(v / bdt) * bdt
    return v ** 2 / (2 * p.b_max) + t_min(r, p)


def can_stop(d_stop, v, p):
    """Commit test at yellow (Sec. 5.2): True = the CAV is held, False = committed.

    commit_rule "h_red" (every trained model): it can stop at least d_s before the line.
    "stop_point": it can stop before the line at all, given the speed actuation, so only CAVs whose
    actuated stopping point is past the line are committed (proof Remark 5).
    """
    if getattr(p, "commit_rule", "h_red") == "stop_point":
        return np.asarray(d_stop, dtype=float) - floor_stop_distance(v, p) >= 0
    return h_red(d_stop, v, p) >= 0


def red_activation(ids, crossed, green, yellow, stoppable, committed, held):
    """Activation rule of Sec. 5.2 (dilemma zone), decided once per yellow.

    ids: CAV ids; crossed, green, yellow, stoppable: boolean arrays over ids (stoppable = can_stop).
    committed: ids let through because they could not stop at yellow onset (h_red inactive).
    held: ids the red barrier has held since their light was last green.
    Both sets are updated in place; returns (committed mask, red_active mask) over ids.

    A CAV joins `committed` at a yellow step where it cannot stop, unless the barrier already
    holds it: the barrier keeps d_stop >= 0, not h_red >= 0 (d_s absorbs the discretisation),
    so a CAV it brought to rest can stand within d_s of the line with h_red < 0, and re-running
    the test would then release it into the red. Both sets are cleared once the CAV crosses or
    its light is green, so the next yellow is decided afresh.
    """
    for vid, c, g, y, s in zip(ids, crossed, green, yellow, stoppable):
        if c or g:
            committed.discard(vid)
            held.discard(vid)
        elif y and not s and vid not in held:
            committed.add(vid)
    com = np.array([vid in committed for vid in ids], dtype=bool)
    red_active = ~np.asarray(crossed, dtype=bool) & ~com & ~np.asarray(green, dtype=bool)
    for vid, r in zip(ids, red_active):
        if r:
            held.add(vid)
    return com, red_active


def _quadratic_upper_root(c2, c1, c0):
    """Largest a with c2 a^2 + c1 a - c0 <= 0 (c2 > 0). NaN where no a satisfies it."""
    disc = c1 ** 2 + 4 * c2 * c0
    root = (-c1 + np.sqrt(np.maximum(disc, 0.0))) / (2 * c2)
    return np.where(disc >= 0, root, np.nan)


def a_red_bound(d_stop, v, p):
    dt, b = p.dt, p.b_max
    c2 = dt ** 2 / (2 * b)
    c1 = dt ** 2 / 2 + v * dt / b
    c0 = p.gamma_c * h_red(d_stop, v, p) - v * dt
    if p.red_linear_approx:
        return c0 / c1
    return _quadratic_upper_root(c2, c1, c0)


def a_green_bound(gap, v, v_lead, a_lead, p):
    dt = p.dt
    num = p.gamma_c * h_green(gap, v, p) + (v_lead - v) * dt + 0.5 * a_lead * dt ** 2
    return num / (p.tau_h * dt + 0.5 * dt ** 2)


def a_stop_bound(gap, v, v_lead, a_lead, p):
    """Optional stopping-distance backstop h_stop = gap + v_l^2/2b - v^2/2b - d_0.

    The discrete condition has the same quadratic form as h_red:
    c2 a^2 + c1 a - c0 <= 0 with c2 = dt^2/2b, c1 = dt^2/2 + v dt / b.
    """
    dt, b = p.dt, p.b_max
    h = gap + v_lead ** 2 / (2 * b) - v ** 2 / (2 * b) - p.d_0
    if getattr(p, "stop_lead_worst_case", False):
        # The leader brakes at b_max this step (proof Def. 3): its stopping point does not move, so
        # h_stop(k+1) = h - T(v, a) and the condition is T(v, a) <= gamma_c h. a_lead is not used.
        const = p.gamma_c * h - v * dt
    else:
        v_lead_next = np.maximum(v_lead + a_lead * dt, 0.0)
        const = (gap + (v_lead - v) * dt + 0.5 * a_lead * dt ** 2 + v_lead_next ** 2 / (2 * b)
                 - v ** 2 / (2 * b) - p.d_0 - (1 - p.gamma_c) * h)
    c2 = dt ** 2 / (2 * b)
    c1 = dt ** 2 / 2 + v * dt / b
    return _quadratic_upper_root(c2, c1, const)


BOUND_NAMES = ("red", "green", "stop", "speed")   # info["binding"] indexes this
B_RED, B_GREEN, B_STOP, B_SPEED = range(4)         # rows of info["binding"]


def cbf_filter(a_raw, v, d_stop, red_active, has_lead, gap, v_lead, a_lead_prev, p):
    """Project raw accelerations onto the phase-dependent safe set.

    All arguments are 1-D arrays of equal length (one entry per CAV).
    Returns (a_star, info) where info holds the bounds and event flags:
      intervened      a* < a_raw because of a barrier (h_red, h_green, h_stop): a safety intervention
      speed_clipped   a* < a_raw because of the speed limit or a_max
      raised          a* > a_raw because of lb (no reversing, a_min): a stopped CAV asked to brake
      binding         index into BOUND_NAMES of the lowest upper bound (the one a downward clip hits)
      infeasible      no acceleration satisfies every constraint: a* = lb (full braking, or -v/dt)
      infeasible_*    that barrier alone has no acceleration >= lb (red_infeasible: h_red's quadratic
                      has no real root at all)
      correction      max(0, a_raw - a*), charged by w_s and summed into corr2
    """
    a_raw = np.asarray(a_raw, dtype=float)
    v = np.asarray(v, dtype=float)
    n = a_raw.shape[0]
    ub_box = np.minimum(p.a_max, (p.v_max - v) / p.dt)
    lb = np.maximum(p.a_min, -v / p.dt)
    no_a = lambda b: np.where(np.isnan(b), -np.inf, b)   # noqa: E731  disc < 0: no acceleration satisfies it

    a_lead = np.full(n, -p.b_max) if p.a_lead_conservative else np.clip(a_lead_prev, -p.b_max, p.a_max)
    has_lead = np.asarray(has_lead, dtype=bool)
    gap = np.where(has_lead, np.asarray(gap, dtype=float), 1e6)   # finite placeholder, masked below
    v_lead = np.where(has_lead, np.asarray(v_lead, dtype=float), 0.0)
    red_active = np.asarray(red_active, dtype=bool)
    d_stop = np.where(red_active, np.asarray(d_stop, dtype=float), 1e6)
    a_g = np.where(has_lead, a_green_bound(gap, v, v_lead, a_lead, p), np.inf)
    a_st = np.full(n, np.inf)
    if p.use_stop_backstop:
        a_st = no_a(np.where(has_lead, a_stop_bound(gap, v, v_lead, a_lead, p), np.inf))
    a_r_root = np.where(red_active, a_red_bound(d_stop, v, p), np.inf)
    red_infeasible = red_active & np.isnan(a_r_root)
    a_r = no_a(a_r_root)

    # Rows in BOUND_NAMES order; on a tie the first row is credited with the clip.
    bounds = np.stack([a_r, a_g, a_st, ub_box])
    ub = bounds.min(axis=0)
    infeasible = ub < lb
    a_star = np.where(infeasible, lb, np.clip(a_raw, lb, np.maximum(ub, lb)))
    lowered = a_star < a_raw - 1e-9
    binding = bounds.argmin(axis=0)
    info = {
        "lower": lb, "upper": ub, "infeasible": infeasible, "red_infeasible": red_infeasible,
        # each barrier's own bound below lb: no acceleration satisfies that barrier
        "infeasible_red": a_r < lb, "infeasible_green": a_g < lb, "infeasible_stop": a_st < lb,
        "binding": binding,
        # slowed below a_raw by a barrier (a safety intervention) or by the speed limit / a_max
        "intervened": lowered & (binding < B_SPEED),
        "speed_clipped": lowered & (binding == B_SPEED),
        # raised above a_raw by lb (no reversing / a_min): a stopped CAV asked to brake, not a safety event
        "raised": a_star > a_raw + 1e-9,
        "correction": np.maximum(0.0, a_raw - a_star),
    }
    return a_star, info
