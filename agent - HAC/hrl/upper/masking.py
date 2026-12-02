"""Phase timers and the upper action mask: minimum pedestrian green G_p and minimum green (Sec. 5.3),
and a maximum green (cfg.max_green, README Departures)."""
import numpy as np


class PhaseTracker:
    """g_elapsed and the pedestrian-green timer, plus the action mask (Sec. 5.3).

    The timers start when the phase's walk starts: with a head start (LPI, delayed_turn) that is
    the start of the head start, which is when the pedestrians get their green. The phase is held
    until ped_elapsed reaches the hold of SignalPlan.ped_hold_seconds: G_p less the clearance
    that follows the phase, as in the repo's MPC agent.
    """

    def __init__(self, cfg, plan):
        self.cfg, self.plan = cfg, plan
        self.k, self.g_elapsed, self.gp, self.hold, self.ped_elapsed = 0, 0.0, 0.0, 0.0, 0.0
        self.started = False

    def begin_green(self, k, ped_counts):
        if k != self.k or not self.started:
            self.k, self.g_elapsed, self.ped_elapsed, self.started = k, 0.0, 0.0, True
            self.gp = self.plan.min_ped_green(k, ped_counts, self.cfg.ped_speed)
            self.hold = self.plan.ped_hold_seconds(k, self.gp)

    def advance(self, dt, green):
        if green:
            self.g_elapsed += dt
            self.ped_elapsed += dt

    @property
    def ped_active(self):
        return self.gp > 0

    @property
    def maxed_out(self):
        """The current phase has had its longest green (cfg.max_green; 0 = no cap)."""
        return self.cfg.max_green > 0 and self.g_elapsed >= self.cfg.max_green

    def mask(self):
        m = np.ones(self.plan.n_phases, np.float32)
        if (self.ped_active and self.ped_elapsed < self.hold) or self.g_elapsed < self.cfg.min_green:
            m[:] = 0.0
            m[self.k] = 1.0
        elif self.maxed_out:        # longest green reached: the phase must change
            m[self.k] = 0.0
        return m
