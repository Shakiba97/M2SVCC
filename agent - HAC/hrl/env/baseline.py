"""Fixed-time Stage 0 baseline for a network without an actuated program (Exclusive).

Cycles through the HAC phases 0, 1, ..., n_phases - 1 with the green durations of the
scenario's static program (the add.xml "my_program" durations) and the scenario's own
clearances and head starts (SignalPlan.option_schedule). Every vehicle is driven by SUMO;
the baseline only sets the signal, so Stage 0 can log B_model trajectories (Sec. 6.1).
"""


class CyclicBaseline:
    def __init__(self, plan, dt):
        self.plan, self.dt = plan, dt
        self.current = None
        self.schedule, self.ptr = [], 0

    def apply(self, env):
        """Set this step's signal (call before env.observe(), so the logged codes are the ones in force)."""
        if self.ptr >= len(self.schedule):
            nxt = 0 if self.current is None else (self.current + 1) % self.plan.n_phases
            n_green = max(1, int(round(self.plan.program_green_seconds[nxt] / self.dt)))
            self.schedule, _ = self.plan.option_schedule(nxt if self.current is None else self.current, nxt, n_green)
            self.current, self.ptr = nxt, 0
        idx = self.schedule[self.ptr]
        self.ptr += 1
        env.set_phase(idx)
        env.bike_lane_change_control(idx)
