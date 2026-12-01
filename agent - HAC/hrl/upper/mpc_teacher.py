"""MPC-MINLP phase teacher for the MPC warm start of the upper level.

At an upper decision the repo's MPC (agent/mpc_agent.py) solves only its slower-scale
problem, the signal plan over its 30 s horizon. The per-lane CAV problems are skipped:
the lower level is not taken from the MPC. The plan is a sequence of SUMO phase indices
with -1 for a clearance step, and the phase it is heading for is its first entry that is
not -1:

    [k, k, ...]        hold k (k = current phase)
    [-1, k2, ...]      switch to k2 (HAC inserts the yellow + all-red itself)

SUMO indices 0..n_phases-1 are the HAC phases k (upper/signal_plan.py; 8 is the all-walk
phase, Exclusive only), so no mapping is needed. The MPC model is the one MpcAgent picks for
the signal set-up in configs/set_parameters.py (slower_Bikes_<set-up>.gms). The teacher is
only consulted when more than one phase is legal (HACController asks it after the G_p /
min-green mask), and the MPC objective uses the same (alpha, beta, gamma) as r_upper. It is
also consulted when the intersection has no vehicles (the repo's MPC skips those moments);
a fallback (hold the current phase) is left only for a failed solve or an illegal phase.

Pedestrian minimum green. HAC's mask holds a phase for G_p counted from the start of its walk
(upper/masking.py). The repo's MPC has its own rule (mpc_agent.py, after each solve): when its
plan is "hold one more step, then change" while a pedestrian waits or walks towards one of the
phase's crossings, it sets extension_steps from the same G_p, and the following solves keep the
phase for extension_steps - 2 more steps (GAMS Gp; step 1 is fixed to the current phase, so 2
holds nothing). That count starts when the MPC plans the end, however long the phase has run,
so after HAC's mask it would hold the phase a second time (5 s for one pedestrian on a 20 m
Concurrent crossing). It is rare here: once HAC's mask lets the teacher be asked, the MPC
mostly plans to change at once, which sets no extension (one extension in 67 solves in a 900 s
test, and the same recording with and without it). By default (mpc_ped_extension False) the
teacher resets the counter before every solve, so the MPC chooses under HAC's rule only.
n_ped_ext counts the solves after which the MPC set an extension that holds (3 or more).

Needs the GAMS Python API (import gams) and GAMS in /opt/gams (the path MpcAgent uses).
"""
import contextlib
import io
import sys
import time

import numpy as np


def mpc_plan_to_phase(plan):
    """Green phase an MPC plan is heading for: its first entry that is not a clearance (-1)."""
    for k in plan:
        if k != -1:
            return int(k)
    return None


class MpcPhaseTeacher:
    """Picks the phase with the MPC; with probability epsilon applies a random legal phase
    instead (the MPC's own choice is still recorded as teacher_k for behaviour cloning)."""

    def __init__(self, paras, env, cfg, epsilon=0.0, seed=0, mpc_ped_extension=False):
        if cfg.preference_conditioned:
            raise ValueError("the MPC teacher uses fixed (alpha, beta, gamma); set preference_conditioned=False")
        try:
            from agent.mpc_agent import MpcAgent
        except ImportError as e:
            raise ImportError("the MPC teacher needs the GAMS Python API (import gams): install gamsapi in this "
                              "environment, matching the GAMS version in /opt/gams") from e
        # Same vehicle / pedestrian / cyclist weights as r_upper (also what the MPC results files are named by).
        paras["weight(Vehicles/Pedestrians/Bikes)"] = (cfg.alpha, cfg.beta, cfg.gamma_bike)
        with contextlib.redirect_stdout(io.StringIO()):
            self.mpc = MpcAgent(paras, "unified_four_legs_three_lanes")
            self.mpc.clear_redundant_gams_files()
        self.paras, self.tls = paras, env.tls
        self.n_phases = env.plan.n_phases
        self.epsilon = epsilon
        self.mpc_ped_extension = mpc_ped_extension
        self.rng = np.random.default_rng(seed)
        self.counts = {"mpc": 0, "noise": 0, "fallback": 0}
        self.n_solves = self.n_failed = self.n_invalid = self.n_ped_ext = 0
        self.solve_seconds = 0.0
        self.first_error = None

    def _solve(self, network_state):
        """The MPC's phase, or None (the solve failed).

        Also solved when the intersection has no vehicles: the slower-scale models no longer
        divide f_dist and f_delay by sum(i, sum(j, vehicle_indi(i,j))) (1 with any vehicle, 0
        without, in GAMS), so an empty intersection solves and the MPC then chooses by its
        pedestrian and cyclist terms and its phase-change cost; with vehicles nothing changes.
        The repo's MPC (main.py) still skips the solve without vehicles and keeps the current phase."""
        state = network_state[self.tls]
        if not self.mpc_ped_extension:          # no extension from an earlier solve (module docstring)
            self.mpc.extension_steps, self.mpc.is_extended = 1, False
        # The MPC sets a new extension only when none is running (mpc_agent.py: it first counts
        # extension_steps down, and is_extended stays set until the next clearance).
        ext_free = not self.mpc.is_extended and self.mpc.extension_steps <= 2
        t0 = time.time()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                self.mpc.gather_static_paras_single_intersection(self.tls, self.paras)
                self.mpc.solve_slower_scale_problem_single_intersection(self.tls, state)
        except Exception as e:  # noqa: BLE001  (GAMS raises several exception types)
            self.n_failed += 1
            if self.first_error is None:
                self.first_error = f"{type(e).__name__}: {e}"
                print(f"MPC teacher: solve failed ({self.first_error}); holding the current phase",
                      file=sys.stderr)
            return None
        finally:
            self.solve_seconds += time.time() - t0
        self.n_solves += 1
        self.n_ped_ext += ext_free and self.mpc.extension_steps > 2
        return mpc_plan_to_phase(self.mpc.slower_scale_solution["following_phases"])

    def choose(self, network_state, current_k, mask):
        """Returns (phase to apply, the MPC's legal phase or -1, source: mpc / noise / fallback)."""
        legal = np.flatnonzero(mask)
        teacher_k = self._solve(network_state)
        if teacher_k is not None and not (0 <= teacher_k < self.n_phases and mask[teacher_k] > 0):
            self.n_invalid += 1                      # e.g. the all-walk phase (index 8) under Concurrent
            teacher_k = None
        if teacher_k is None:
            k, source = (current_k if mask[current_k] > 0 else int(legal[0])), "fallback"
        else:
            k, source = teacher_k, "mpc"
        if self.epsilon > 0 and self.rng.random() < self.epsilon:
            k, source = int(self.rng.choice(legal)), "noise"
        self.counts[source] += 1
        return int(k), (-1 if teacher_k is None else int(teacher_k)), source

    def summary(self):
        n = max(self.n_solves + self.n_failed, 1)
        return {"teacher_mpc": self.counts["mpc"], "teacher_noise": self.counts["noise"],
                "teacher_fallback": self.counts["fallback"], "teacher_solves": self.n_solves,
                "teacher_failed": self.n_failed, "teacher_invalid": self.n_invalid,
                "teacher_ped_ext": self.n_ped_ext,
                "teacher_solve_s": round(self.solve_seconds / n, 2)}

    def close(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.mpc.clear_redundant_gams_files()
        self.mpc.close()    # the agent's own GAMS working folder
