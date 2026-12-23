"""Phase timers and the upper action mask: minimum pedestrian green G_p and minimum green (Sec. 5.3),
a maximum green (cfg.max_green, README Departures) and a gap-out (cfg.gap_out, README Departures 26)."""
import numpy as np

from .state import phase_green_links


class PhaseTracker:
    """g_elapsed and the pedestrian-green timer, plus the action mask (Sec. 5.3).

    The timers start when the phase's walk starts: with a head start (LPI, delayed_turn) that is
    the start of the head start, which is when the pedestrians get their green. The phase is held
    until ped_elapsed reaches the hold of SignalPlan.ped_hold_seconds: G_p less the clearance
    that follows the phase, as in the repo's MPC agent.

    empty_s: seconds in a row the current green has served no one (note_service); gap_block, set by
    the controller before mask(): the gap-out applies now (gap_out_state), so holding is illegal.
    """

    def __init__(self, cfg, plan):
        self.cfg, self.plan = cfg, plan
        self.k, self.g_elapsed, self.gp, self.hold, self.ped_elapsed = 0, 0.0, 0.0, 0.0, 0.0
        self.started = False
        self.empty_s, self.gap_block = 0.0, False

    def begin_green(self, k, ped_counts):
        if k != self.k or not self.started:
            self.k, self.g_elapsed, self.ped_elapsed, self.started = k, 0.0, 0.0, True
            self.gp = self.plan.min_ped_green(k, ped_counts, self.cfg.ped_speed)
            self.hold = self.plan.ped_hold_seconds(k, self.gp)
            self.empty_s = 0.0

    def advance(self, dt, green):
        if green:
            self.g_elapsed += dt
            self.ped_elapsed += dt

    def note_service(self, dt, served):
        """One step of the current phase's green: served (gap_out_state) resets the empty-green timer."""
        self.empty_s = 0.0 if served else self.empty_s + dt

    @property
    def ped_active(self):
        return self.gp > 0

    @property
    def maxed_out(self):
        """The current phase has had its longest green (cfg.max_green; 0 = no cap)."""
        return self.cfg.max_green > 0 and self.g_elapsed >= self.cfg.max_green

    @property
    def forced_hold(self):
        """Minimum green or the pedestrian hold: the current phase is the only legal one."""
        return (self.ped_active and self.ped_elapsed < self.hold) or self.g_elapsed < self.cfg.min_green

    def mask(self):
        m = np.ones(self.plan.n_phases, np.float32)
        if self.forced_hold:
            m[:] = 0.0
            m[self.k] = 1.0
        elif self.maxed_out or self.gap_block:   # longest green reached / gapped out: the phase must change
            m[self.k] = 0.0
        return m


def gap_out_state(cfg, plan, k, *, link, dist, v, ped_counts, extra_bikes=()):
    """(served, waiting) for phase k right now (cfg.gap_out, README Departures 26).

    Arrays over the road users before a stop line: link (signal link, -1 if none), dist (metres to
    the line), v. served: a car or cyclist within cfg.gap_out_dist on a link green in phase k, a
    pedestrian waiting for one of its crossings (ped_counts), or a cyclist waiting inside the junction
    for its second stage (extra_bikes: (link, v)) on such a link. waiting: someone standing (v < 0.1)
    at a link red in phase k that another phase serves, a pedestrian waiting for such a crossing, or
    a junction cyclist waiting for such a link. Links green in every phase tell nothing and are left out.
    """
    G = getattr(plan, "_gap_green_links", None)
    if G is None:                       # cached on the plan: called every step
        G = plan._gap_green_links = phase_green_links(plan)
    P, NL = G.shape
    link, dist, v = np.asarray(link, np.int64), np.asarray(dist, float), np.asarray(v, float)
    ok = (link >= 0) & (link < NL)
    near = np.zeros(NL, bool)
    near[link[ok & (dist <= cfg.gap_out_dist)]] = True
    stand = np.zeros(NL, bool)
    stand[link[ok & (v < 0.1)]] = True
    for c in plan.crossing_ids:
        lc = plan.crossing_link.get(c)
        if lc is not None and 0 <= lc < NL and ped_counts.get(c, 0) > 0:
            near[lc] = stand[lc] = True
    for lb, vb in extra_bikes:
        if 0 <= lb < NL:
            near[lb] = True
            stand[lb] |= vb < 0.1
    served = bool((G[k] & near).any())
    waiting = bool((~G[k] & G.any(0) & stand).any())
    return served, waiting
