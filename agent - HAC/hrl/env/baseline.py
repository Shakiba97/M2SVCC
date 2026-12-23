"""Signal baselines that drive the HAC's own signal states (SignalPlan) every 0.5 s.

CyclicBaseline: the fixed-time Stage 0 baseline for a network without an actuated program
(Exclusive). Cycles through the HAC phases 0, 1, ..., n_phases - 1 with the green durations of
the scenario's static program (the add.xml "my_program" durations) and the scenario's own
clearances and head starts (SignalPlan.option_schedule). Every vehicle is driven by SUMO; the
baseline only sets the signal, so Stage 0 can log B_model trajectories (Sec. 6.1).

DualRingActuated: a fully actuated, NEMA-style dual-ring controller (program "dualring") for the
Concurrent set-ups, as an evaluation baseline (README Departures 28). See its docstring.

MaxPressure: multimodal max-pressure on the HAC's phases (program "maxpressure"), as an evaluation
baseline: the upper SAC's decision points, constraints and weights with a greedy weighted-queue rule
instead of the policy (README Departures 30). See its docstring.

SumoProgramSignal: the repo's actuated program, timed by SUMO, as the signal under the HAC's CAV layer
(program "actuated_cav", README Departures 31). See its docstring.

push_button_program / ActuatedPushButton: the repo's actuated program with a pedestrian push button
(program "actuated_pb", README Departures 32). See their docstrings.
"""
import itertools
import xml.etree.ElementTree as ET

import numpy as np


class CyclicBaseline:
    def __init__(self, plan, dt):
        self.plan, self.dt = plan, dt
        self.current = None
        self.schedule, self.ptr = [], 0

    def apply(self, env, network_state=None):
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




class DualRingActuated:
    """Fully actuated dual-ring (NEMA-style) control of the HAC's 8 phases: an evaluation baseline
    (program "dualring", README Departures 28).

    Movements. The 8 HAC phases are the 8 combinations of a dual-ring controller. For each side of
    the barrier (N-S: phases 0-3, E-W: 4-7) the four movement groups (NEMA phases) are read off the
    phases' green links: left of approach a = green in "a only" and in "both lefts", through of a =
    green in "a only" and in "both throughs"; the same for b. Ring 1 = [left b, through a], ring 2 =
    [left a, through b] (lead-lead lefts); (ring 1 group, ring 2 group) is the HAC phase shown.
    Links green in every phase (cyclist right turns) belong to no group. A crossing belongs to the
    through group whose phases show it green.

    Detection (ideal, per lane): a stop-line zone of det_length on every car and bike lane. Any road
    user in it calls the group its lane's links belong to; only one moving at extend_speed or more
    extends that group's green (a road user standing in the zone, e.g. a right-turner waiting for
    pedestrians or a queue blocked downstream, does not hold the green: as SUMO's actuated
    jam-threshold, or detectors switched to call-only after the start of green). Waiting pedestrians call the group of
    their crossing (push button); cyclists waiting inside the junction for the second stage of a
    left turn call the group of the link that releases them (plan.second_stage_link).

    Logic (per ring, as a NEMA controller):
    - a group may end once it has had its minimum green (min_left / min_thru, if it was called when it
      started) and its pedestrian hold, and either its lanes have been empty for passage seconds
      (gap-out) or its max timer (green time while a call waits on a group not green) reached
      max_green (max-out). With no call waiting elsewhere it rests in green.
    - a ring's left, when it ends, moves on to the ring's through if the through is called; else the
      ring is ready at the barrier (the left stays green, unused, until the barrier is crossed).
    - a ring's through, when it may end, makes the ring ready at the barrier.
    - when both rings are ready and a call waits on the other side, the barrier is crossed; with no
      call there but a left call waiting on this side, the side is served again (the other side
      skipped); with no waiting call the phase rests.
    - entering a side, each ring starts with its left if called, else with its through.
    Transitions. Crossing the barrier (or serving a side again) uses the HAC's clearance of the phase
    being left (SignalPlan.clearance_steps: flashing don't-walk if it serves a crossing, yellow,
    all-red). With overlap (the default, as a real dual-ring controller), a ring moving from its left
    to its through within a side clears only the ending left (yellow_time, then all_red_time red)
    while the other ring's movement stays green; the new through starts after it. These intermediate
    states are not among the HAC's, so the controller sets signal strings
    (setRedYellowGreenState); overlap=False uses the HAC's full clearance for those changes too.
    Pedestrian minimum: the HAC's (and the MPC's) G_p rule per crossing: a through group that starts
    with pedestrians waiting for its crossing is held G_p less the clearance after it.
    """

    SIDES = ({"both_thru": 0, "a_only": 1, "b_only": 2, "both_left": 3},
             {"both_thru": 4, "a_only": 5, "b_only": 6, "both_left": 7})

    def __init__(self, plan, cfg, *, min_left=5.0, min_thru=10.0, max_green=45.0, passage=3.0,
                 det_length=20.0, extend_speed=1.0, overlap=True, min_stage=None, four_phase=False):
        if plan.n_phases != 8 or plan.scenario.phasing != "Concurrent":
            raise ValueError("DualRingActuated needs the 8-phase Concurrent set-ups")
        self.plan, self.cfg, self.dt = plan, cfg, cfg.dt
        self.max_green, self.passage, self.det_length, self.overlap = max_green, passage, det_length, overlap
        self.extend_speed = extend_speed
        # four_phase (program "dualring4"): only the 4 phases of the repo's actuated program (both throughs,
        # both lefts, per side); the two rings move together, so the single-approach phases never show.
        self.four_phase = four_phase
        if plan.scenario.lpi_time > 0:
            self.overlap = False     # a pedestrian head start needs the HAC's full change (start_steps)
        self.min_stage = cfg.min_green if min_stage is None else min_stage
        greens = [{i for i, c in enumerate(s) if c in "Gg"} for s in plan.green_states]
        self.always = set.intersection(*greens)
        G = [g - self.always for g in greens]
        # groups[g] = dict(side, ring, pos (0 left, 1 through), links); stage_of[side][(pos1, pos2)] = HAC phase
        self.groups, self.stage_of, self.ring_groups = [], [], []
        for s, S in enumerate(self.SIDES):
            a, b, lefts, thrus = G[S["a_only"]], G[S["b_only"]], G[S["both_left"]], G[S["both_thru"]]
            left_a, thru_a, left_b, thru_b = a & lefts, a & thrus, b & lefts, b & thrus
            parts = (left_a, thru_a, left_b, thru_b)
            if (not all(parts) or left_a | left_b != lefts or thru_a | thru_b != thrus
                    or left_a | thru_a != a or left_b | thru_b != b
                    or any(x & y for i, x in enumerate(parts) for y in parts[i + 1:])):
                raise ValueError(f"side {s}: the HAC phases are not the 4 combinations of 2 rings")
            ids = []
            for r, ring in enumerate(((left_b, thru_a), (left_a, thru_b))):
                ids.append([])
                for pos, links in enumerate(ring):
                    ids[r].append(len(self.groups))
                    self.groups.append({"side": s, "ring": r, "pos": pos, "links": links})
            self.ring_groups.append(ids)
            self.stage_of.append({(0, 0): S["both_left"], (0, 1): S["b_only"],
                                  (1, 0): S["a_only"], (1, 1): S["both_thru"]})
        for k in range(8):       # every phase is exactly the union of its two groups
            s = 0 if k < 4 else 1
            (p1, p2), = [key for key, v in self.stage_of[s].items() if v == k]
            if self.groups[self.ring_groups[s][0][p1]]["links"] | self.groups[self.ring_groups[s][1][p2]]["links"] != G[k]:
                raise ValueError(f"phase {k} is not the union of its ring groups")
        group_of_link = {l: g for g, grp in enumerate(self.groups) for l in grp["links"]}
        self.lane_group = {}
        for lane in plan.road_lane_ids:
            gs = {group_of_link[l] for l in plan.lane_links[lane] if l in group_of_link}
            if len(gs) > 1:
                raise ValueError(f"lane {lane} feeds more than one movement group {gs}")
            if gs:
                self.lane_group[lane] = gs.pop()
        self.crossing_group = {c: group_of_link[l] for c, l in plan.crossing_link.items() if l in group_of_link}
        self.second_stage_group = {l: group_of_link[l] for l in plan.second_stage_link.values() if l in group_of_link}
        n = len(self.groups)
        self.min_of = np.array([(min_left if grp["pos"] == 0 else min_thru) for grp in self.groups])
        self.crossings_of = [[c for c, gg in self.crossing_group.items() if gg == g] for g in range(n)]
        # the clearance after a through group's walk: its side's "both throughs" clearance (FDW, yellow, all-red)
        self.walk_clearance = [plan.clearance_seconds(self.SIDES[grp["side"]]["both_thru"]) for grp in self.groups]
        sc = plan.scenario
        self.n_yellow, self.n_red = int(round(sc.yellow_time / self.dt)), int(round(sc.all_red_time / self.dt))
        self.last_occ = np.full(n, -np.inf)
        self.g_time, self.max_timer, self.hold = np.zeros(n), np.zeros(n), np.zeros(n)
        self.called_at_start = np.zeros(n, bool)
        self.lane_len = None
        self.started, self.side, self.pos = False, None, [0, 0]
        self.stage, self.stage_time = None, 0.0
        self.queue, self.target, self.pending = [], None, None     # queue: [(state string, groups green)]
        self._last_state = None
        self.counts = {k: 0 for k in ("dr_stage_changes", "dr_barrier_crossings", "dr_reservice", "dr_ring_advances",
                                      "dr_gap_outs", "dr_max_outs", "dr_ped_holds", "dr_left_skips",
                                      "dr_thru_rests")}
        self.trace = []          # (t, event, phase shown, detail)

    # ------------------------------------------------------------------ helpers
    def group_name(self, g):
        grp = self.groups[g]
        return f"{'NS' if grp['side'] == 0 else 'EW'}-r{grp['ring'] + 1}-{'left' if grp['pos'] == 0 else 'thru'}"

    def shown_groups(self):
        return {self.ring_groups[self.side][0][self.pos[0]], self.ring_groups[self.side][1][self.pos[1]]}

    def _set(self, traci, state):
        if state != self._last_state:
            traci.trafficlight.setRedYellowGreenState(self.plan.tls_id, state)
            self._last_state = state

    def _detect(self, env, network_state, traci, t):
        if self.lane_len is None:
            self.lane_len = {lane: traci.lane.getLength(lane) for lane in self.lane_group}
        calls = set()
        for lane, g in self.lane_group.items():
            edge = self.lane_len[lane] - self.det_length
            for vid in traci.lane.getLastStepVehicleIDs(lane):
                if traci.vehicle.getLanePosition(vid) >= edge:
                    calls.add(g)                     # presence calls the group
                    if traci.vehicle.getSpeed(vid) >= self.extend_speed:
                        self.last_occ[g] = t         # only moving traffic extends its green

        ped_counts = env.pedestrian_stats(network_state)[0] if network_state is not None else {}
        for c, n_waiting in ped_counts.items():
            if n_waiting > 0 and c in self.crossing_group:
                calls.add(self.crossing_group[c])
        for link2, _ in env.junction_cyclist_links():
            if link2 in self.second_stage_group:
                calls.add(self.second_stage_group[link2])
        return calls, ped_counts

    def _begin_group(self, g, calls):
        self.g_time[g] = self.max_timer[g] = self.hold[g] = 0.0
        self.called_at_start[g] = g in calls

    def _enter_side(self, s, calls, t):
        """Each ring starts with its left if called, else with its through (the left skipped)."""
        self.side = s
        any_left = any(self.ring_groups[s][r][0] in calls for r in (0, 1))
        for r in (0, 1):
            left, thru = self.ring_groups[s][r]
            self.pos[r] = (0 if any_left else 1) if self.four_phase else (0 if left in calls else 1)
            if self.pos[r] == 1:
                self.counts["dr_left_skips"] += 1
                if thru not in calls:
                    self.counts["dr_thru_rests"] += 1
            self._begin_group(self.ring_groups[s][r][self.pos[r]], calls)

    def _ends(self, g, t):
        """(may end, reason): minimum green and pedestrian hold served, then gap-out or max-out."""
        if self.stage_time < self.min_stage - 1e-9 or self.g_time[g] < self.hold[g] - 1e-9:
            return False, None
        if self.called_at_start[g] and self.g_time[g] < self.min_of[g] - 1e-9:
            return False, None
        if t - self.last_occ[g] >= self.passage - 1e-9:
            return True, "gap"
        if self.max_timer[g] >= self.max_green - 1e-9:
            return True, "max"
        return False, None

    def _count(self, green_groups, calls):
        waiting = bool(calls - green_groups)
        for g in green_groups:
            self.g_time[g] += self.dt
            if waiting:
                self.max_timer[g] += self.dt

    # ------------------------------------------------------------------ control
    def apply(self, env, network_state=None):
        """Set the signal for the coming 0.5 s step (once per step, before simulationStep)."""
        from .sumo_env import traci
        t = traci.simulation.getTime()
        calls, ped_counts = self._detect(env, network_state, traci, t)
        if not self.started:                         # start: N-S side, shown at once
            self.started = True
            self._enter_side(0, calls, t)
            self._show_stage(self.stage_of[0][tuple(self.pos)], self.shown_groups(), ped_counts, t)
        elif self.queue:                             # a transition is running
            self._run_queue(traci, calls)
            return
        elif self.pending is not None:               # the transition has ended: the new phase starts
            (k, starting), self.pending = self.pending, None
            self._show_stage(k, starting, ped_counts, t)
        else:
            self._decide(calls, t)
            if self.queue:                           # a change was decided: its first step now
                self._run_queue(traci, calls)
                return
        self._set(traci, self.plan.green_states[self.stage])
        self._count(self.shown_groups(), calls)
        self.stage_time += self.dt

    def _run_queue(self, traci, calls):
        state, green_groups = self.queue.pop(0)
        self._set(traci, state)
        self._count(green_groups, calls)
        if not self.queue:
            self.pending = self.target

    def _show_stage(self, k, starting, ped_counts, t):
        self.stage, self.stage_time = k, 0.0
        for g in starting:                           # the walk of a starting through group
            gp = 0.0
            for c in self.crossings_of[g]:
                n_waiting = ped_counts.get(c, 0)
                if n_waiting > 0:
                    length, width = self.plan.crossing_geom[c]
                    gp = max(gp, 3.2 + length / self.cfg.ped_speed + 2.7 * n_waiting / (width * 3.28))
            self.hold[g] = max(0.0, gp - self.walk_clearance[g]) if gp > 0 else 0.0
            if self.hold[g] > 0:
                self.counts["dr_ped_holds"] += 1
        self.trace.append((t, "green", k, {self.group_name(g): round(float(self.hold[g]), 1) for g in starting}))

    def _start_change(self, new_k, queue, starting, t, why):
        self.counts["dr_stage_changes"] += 1
        self.trace.append((t, "change", self.stage, (new_k, why)))
        self.target = (new_k, starting)
        self.queue = list(queue)
        if not self.queue:
            self.pending, self.target = self.target, None

    def _full_clearance(self, old_k, new_k):
        return [(self.plan.all_states[i], set()) for i in self.plan.clearance_steps(old_k) + self.plan.start_steps(new_k)]

    def _decide(self, calls, t):
        s = self.side
        shown = self.shown_groups()
        waiting = calls - shown
        ready, moves = [False, False], []
        if self.four_phase and self.pos == [0, 0]:  # both lefts end together (no single-approach phase)
            ends = [self._ends(self.ring_groups[s][r][0], t) for r in (0, 1)]
            if not (ends[0][0] and ends[1][0] and waiting):
                return
            if any(self.ring_groups[s][r][1] in calls for r in (0, 1)):
                moves = [(0, ends[0][1]), (1, ends[1][1])]
            else:
                ready = [True, True]
        else:
            for r in (0, 1):
                left, thru = self.ring_groups[s][r]
                g = self.ring_groups[s][r][self.pos[r]]
                ends, reason = self._ends(g, t)
                if self.pos[r] == 0:
                    if ends and waiting:             # a left ends only if someone waits elsewhere
                        if thru in calls:
                            moves.append((r, reason))
                        else:
                            ready[r] = True
                else:
                    ready[r] = ends
        old_k = self.stage
        if moves:                                    # ring(s) move from the left to the through
            ending, starting, why = set(), set(), []
            for r, reason in moves:
                left, thru = self.ring_groups[s][r]
                ending.add(left)
                starting.add(thru)
                self.pos[r] = 1
                self._begin_group(thru, calls)
                self.counts["dr_gap_outs" if reason == "gap" else "dr_max_outs"] += 1
                why.append(f"{self.group_name(left)} {reason}")
            self.counts["dr_ring_advances"] += 1
            new_k = self.stage_of[s][tuple(self.pos)]
            if self.overlap:                         # only the ending left clears; the rest stays green
                cont = shown - ending
                x = self.plan.green_states[old_k]
                e = set().union(*(self.groups[g]["links"] for g in ending))
                yel = "".join("y" if i in e else c for i, c in enumerate(x))
                red = "".join("r" if i in e else c for i, c in enumerate(x))
                queue = [(yel, cont)] * self.n_yellow + [(red, cont)] * self.n_red
            else:
                queue, starting = self._full_clearance(old_k, new_k), self.shown_groups()
            self._start_change(new_k, queue, starting, t, "; ".join(why))
            return
        if not (ready[0] and ready[1]):
            return
        other = 1 - s
        other_calls = any(g in calls for r in (0, 1) for g in self.ring_groups[other][r])
        left_calls_here = any(self.ring_groups[s][r][0] in calls and self.pos[r] == 1 for r in (0, 1))
        if not (other_calls or left_calls_here):
            return                                   # rest in green
        for g in shown:
            reason = self._ends(g, t)[1]
            if reason:
                self.counts["dr_gap_outs" if reason == "gap" else "dr_max_outs"] += 1
        if other_calls:
            self.counts["dr_barrier_crossings"] += 1
            self._enter_side(other, calls, t)
            why = "barrier"
        else:
            self.counts["dr_reservice"] += 1
            self._enter_side(s, calls, t)
            why = "re-service"
        new_k = self.stage_of[self.side][tuple(self.pos)]
        self._start_change(new_k, self._full_clearance(old_k, new_k), self.shown_groups(), t, why)

    def summary(self):
        return dict(self.counts)


class MaxPressure:
    """Multimodal max-pressure control of the HAC's phases: an evaluation baseline (program
    "maxpressure", README Departures 30). The non-learned counterpart of the upper SAC: the same
    phases, decision points, constraints and mode weights; only the choice rule differs.

    Pressure, per movement (signal link l), as max-pressure is defined (Varaiya 2013). At an isolated
    intersection the exits are sinks, so the downstream term is zero and a phase's pressure is the
    weighted queue of the movements it gives green:
        P_k = sum_l G[k, l] w_l,
        w_l = alpha q_car,l + gamma lam_bike q_bike,l + beta lam_ped N_l
    q_car,l / q_bike,l: halting cars / cyclists (v < 0.1) before the line whose next signal link is l
    (cyclists counted as cyclists in whichever lane they ride), the cyclists waiting inside the junction
    for the second stage of a left turn at their second-stage link (cfg.count_junction_cyclists);
    N_l: pedestrians waiting for the crossing whose link is l. G: phase_green_links (upper/state.py),
    the links each phase gives green, with the links green in every phase (the cyclists' right turns)
    left out: they tell the phases nothing apart. The SAC's per-phase demand inputs (phase_demand) count
    the same way. (alpha, beta, gamma) = cfg.alpha, cfg.beta, cfg.gamma_bike, the SAC's preference
    weights; with lam_ped = lam_bike = 1 a waiting person of each mode counts as in the SAC's cost, which
    sums delay per person. The pedestrian term is PQ-MP's (Liu, Gayah, Levin 2024: lambda-scaled
    pedestrian queues); the cyclist term is ours. No saturation-flow factor: every queued road user of
    a mode counts the same.

    Decisions, as the upper SAC's (hac_loop.py): at each option boundary (after the clearance and a
    cfg.window green) the phase with the largest pressure among the legal ones of PhaseTracker.mask
    (minimum green, pedestrian hold G_p, cfg.max_green, gap-out cfg.gap_out); a change runs
    plan.option_schedule (flashing don't-walk, yellow, all-red, head start). Ties: the current phase
    if legal, else the lowest index. With nobody waiting it rests in the current phase.

    Guard (Ped-MP style; Xu, Bika, Levin 2024): when a movement has a road user or pedestrian who has
    waited guard seconds or more (SUMO waiting time; road users within cfg.control_range of the line),
    the choice is restricted to the legal phases giving the longest such wait's link green (if none
    is legal, the mask alone decides). guard = 0: off. Pure queue max-pressure can leave a lone
    pedestrian or a light movement waiting while heavier queues alternate.

    (Before 12 Dec 2026 ~20:00 the queues were counted per lane with SignalPlan's lane service matrices.
    A bike lane holding the always-green right turn was then "served" by every phase, so its cyclists,
    and the junction cyclists added to it, never changed the choice; the guard ignored them too.)
    """

    def __init__(self, plan, cfg, *, guard=None, lam_ped=None, lam_bike=None):
        from ..upper.masking import PhaseTracker
        from ..upper.state import phase_green_links
        self.plan, self.cfg, self.dt = plan, cfg, cfg.dt
        self.guard = cfg.mp_guard if guard is None else guard
        self.lam_ped = cfg.mp_lam_ped if lam_ped is None else lam_ped
        self.lam_bike = cfg.mp_lam_bike if lam_bike is None else lam_bike
        self.w = np.array([cfg.alpha, cfg.beta, cfg.gamma_bike], float)
        self.tracker = PhaseTracker(cfg, plan)
        self.n_window = int(round(cfg.window / cfg.dt))
        self.sched, self.n_clear, self.k, self.ptr = [], 0, 0, 0
        self.G = phase_green_links(plan).astype(float)       # [P, n_links], always-green links left out
        self.n_links = self.G.shape[1]
        self.served = self.G.any(0)                           # links some phase (not every phase) gives green
        self.crossing_links = [(c, plan.crossing_link[c]) for c in plan.crossing_ids
                               if 0 <= plan.crossing_link.get(c, -1) < self.n_links
                               and self.served[plan.crossing_link[c]]]
        self.counts = {k: 0 for k in ("mp_decisions", "mp_phase_changes", "mp_forced", "mp_max_outs",
                                      "mp_gap_outs", "mp_guard_active", "mp_guard_used")}

    # ------------------------------------------------------------------ pure parts (tests/test_baseline.py)
    def link_load(self, link, v, bike, ped_counts, extra_bikes=()):
        """w_l per signal link (see the class docstring). link, v, bike: arrays over the road users before
        the line; extra_bikes: (second-stage link, speed) of the junction cyclists."""
        load = np.zeros(self.n_links)
        link, v, bike = np.asarray(link, np.int64), np.asarray(v, float), np.asarray(bike, bool)
        halt = (link >= 0) & (link < self.n_links) & (v < 0.1)
        np.add.at(load, link[halt & ~bike], self.w[0])
        np.add.at(load, link[halt & bike], self.w[2] * self.lam_bike)
        for lb, vb in extra_bikes:
            if 0 <= lb < self.n_links and vb < 0.1:
                load[lb] += self.w[2] * self.lam_bike
        for c, lc in self.crossing_links:
            load[lc] += self.w[1] * self.lam_ped * ped_counts.get(c, 0)
        return load

    def pressures(self, load):
        """P_k for every phase k."""
        return self.G @ np.asarray(load, float)

    def link_waits(self, link, x, wait, ped_longest):
        """Longest current wait per signal link: road users before the line within cfg.control_range
        (link, x, wait arrays over them) and the pedestrians waiting for each served crossing."""
        lw = np.zeros(self.n_links)
        link, x, wait = np.asarray(link, np.int64), np.asarray(x, float), np.asarray(wait, float)
        m = (link >= 0) & (link < self.n_links) & (x >= -self.cfg.control_range)
        np.maximum.at(lw, link[m], wait[m])
        for c, lc in self.crossing_links:
            lw[lc] = max(lw[lc], ped_longest.get(c, 0.0))
        return lw

    def guard_column(self, link_wait):
        """Phases (n_phases,) giving green to the link with the longest current wait, if it is at or past
        the guard; else None. Links green in every phase are left out."""
        if self.guard <= 0:
            return None
        lw = np.where(self.served, np.asarray(link_wait, float), 0.0)
        lmax = int(np.argmax(lw)) if len(lw) else 0
        return self.G[:, lmax] if len(lw) and lw[lmax] >= self.guard - 1e-9 else None

    def choose(self, pressure, mask, guard_col=None):
        """The phase with the largest pressure among the legal ones (restricted to guard_col's phases if
        any of them is legal); ties: the current phase, else the lowest index."""
        allowed = np.asarray(mask) > 0
        if guard_col is not None:
            self.counts["mp_guard_active"] += 1
            g = allowed & (np.asarray(guard_col) > 0)
            if g.any():
                allowed = g
                self.counts["mp_guard_used"] += 1
        cand = np.flatnonzero(allowed)
        top = cand[pressure[cand] >= pressure[cand].max() - 1e-9]
        return int(self.tracker.k) if self.tracker.k in top else int(top[0])

    # ------------------------------------------------------------------ control
    def apply(self, env, network_state=None):
        """Set the signal for the coming 0.5 s step (once per step, before simulationStep)."""
        from ..upper.masking import gap_out_state
        cfg, plan, tr = self.cfg, self.plan, self.tracker
        obs = env.observe()
        ped_counts, _, _, ped_longest = (env.pedestrian_stats(network_state) if network_state is not None
                                         else ({}, {}, {}, {}))
        before = obs["x"] < 0
        jc = env.junction_cyclist_links()
        if self.ptr >= len(self.sched):              # option boundary: a new decision
            tr.gap_block = False
            if cfg.gap_out > 0 and tr.started and tr.empty_s >= cfg.gap_out:
                _, waiting = gap_out_state(cfg, plan, tr.k, link=obs["link"][before], dist=-obs["x"][before],
                                           v=obs["v"][before], ped_counts=ped_counts, extra_bikes=jc)
                tr.gap_block = waiting
            mask = tr.mask()
            self.counts["mp_decisions"] += 1
            if mask.sum() == 1:
                self.counts["mp_forced"] += 1
            elif tr.maxed_out and mask[tr.k] == 0:
                self.counts["mp_max_outs"] += 1
            elif tr.gap_block and not tr.forced_hold:
                self.counts["mp_gap_outs"] += 1
            link, x = obs["link"][before], obs["x"][before]
            load = self.link_load(link, obs["v"][before], obs["is_bike"][before], ped_counts, jc)
            guard_col = self.guard_column(self.link_waits(link, x, obs["wait"][before], ped_longest))
            k = self.choose(self.pressures(load), mask, guard_col)
            self.sched, self.n_clear = plan.option_schedule(tr.k, k, self.n_window)
            self.k, self.ptr = k, 0
            self.counts["mp_phase_changes"] += int(self.n_clear > 0)
        idx = self.sched[self.ptr]
        env.set_phase(idx)
        env.bike_lane_change_control(idx)
        # phase timers, as hac_loop.py step (6)
        if self.ptr == self.n_clear:
            tr.begin_green(self.k, ped_counts)
        tr.advance(self.dt, self.ptr >= self.n_clear)
        if cfg.gap_out > 0 and self.ptr >= self.n_clear:
            served, _ = gap_out_state(cfg, plan, self.k, link=obs["link"][before], dist=-obs["x"][before],
                                      v=obs["v"][before], ped_counts=ped_counts, extra_bikes=jc)
            tr.note_service(self.dt, served)
        self.ptr += 1

    def summary(self):
        return dict(self.counts)


class SumoProgramSignal:
    """The repo's actuated program (SUMO's own actuated tlLogic, add_actuated_*.xml: phases 0, 3, 4, 7
    in a fixed order, gap-based, min 20 / 10 s, max 45 s) as the signal under the HAC's CAV layer:
    program "actuated_cav" (README Departures 31). SUMO times the phases; HACController follows them
    and never sets the signal.

    What the CAV layer is told (the controller's committed plan, as options in the HAC's state indices,
    the information the upper SAC gives its own CAVs):
    - in a green: the green holds for one window (cfg.window). The program may end it sooner (gap-out);
      the option is then replaced as soon as the change shows;
    - from the start of a change: the rest of its clearance (fixed durations: flashing don't-walk,
      yellow, all-red) and the next green of the fixed order, then one window of it (exact).
    Beyond the option the planner predicts that the phase holds (WorldModelPlanner.phase_prediction
    "hold"), so GLOSA gets a green time only once a change has started. The state in force is read from
    SUMO before each step: a change the program makes during a step reaches the CAVs 0.5 s late, as a
    SPaT message would (the CAVs keep SUMO's red-light checks, cav_speed_mode 31).

    State mapping: each program state is the HAC state with the same string, else the nearest one (two
    clearance states differ on bike links: the NS flashing don't-walk's link 16/23 typo, README Decisions,
    and the EW yellow's links 8, 21, 22); the codes the CBF sees are SUMO's own state string.
    """

    def __init__(self, plan, cfg, add_file=None, program_id="actuated_program", pb_info=None):
        """add_file: the program actually loaded (for "actuated_pb_cav" the run's push-button copy, with pb_info
        from push_button_program: its variants count as the green they vary, README Departures 32)."""
        self.plan, self.cfg, self.dt = plan, cfg, cfg.dt
        add_file = add_file or plan.scenario.config_file("actuated", "additional-files")
        tl = next(t for t in ET.parse(add_file).getroot().iter("tlLogic") if t.get("programID") == program_id)
        self.states, self.steps, self.hac_idx, self.green_k, self.next_of = [], [], [], [], []
        phases = [ph for ph in tl if ph.tag == "phase"]
        for i, ph in enumerate(phases):
            self.next_of.append(int(ph.get("next")) if ph.get("next") is not None else (i + 1) % len(phases))
            s = ph.get("state")
            self.states.append(s)
            self.steps.append(int(round(float(ph.get("duration")) / self.dt)))
            exact = [j for j, x in enumerate(plan.all_states) if x == s]
            j = exact[0] if exact else min(range(len(plan.all_states)),
                                            key=lambda j: sum(a != b for a, b in zip(plan.all_states[j], s)))
            self.hac_idx.append(j)
            self.green_k.append(j if ph.get("minDur") is not None and j < plan.n_phases else None)
        for (i, _), idx in (pb_info or {}).get("variant", {}).items():
            self.green_k[idx] = self.green_k[i]       # a push-button variant is its green (with crosswalks red)
        if not any(k is not None for k in self.green_k):
            raise ValueError(f"{add_file}: no actuated green phase")
        self.expect = None            # (program phase, hold) the current option assumed
        self.counts = {"ext_options": 0, "ext_hold_cut": 0}

    def option_at(self, i, spent_steps, n_window):
        """(k, schedule, n_clear) from program phase i, spent_steps into it."""
        if self.green_k[i] is not None:
            return self.green_k[i], [self.hac_idx[i]] * n_window, 0
        clear = [self.hac_idx[i]] * max(0, self.steps[i] - spent_steps)
        j = self.next_of[i]
        while self.green_k[j] is None:
            clear += [self.hac_idx[j]] * self.steps[j]
            j = self.next_of[j]
        return self.green_k[j], clear + [self.hac_idx[j]] * n_window, len(clear)

    def option(self, n_window):
        from .sumo_env import traci
        i = traci.trafficlight.getPhase(self.plan.tls_id)
        spent = int(round(traci.trafficlight.getSpentDuration(self.plan.tls_id) / self.dt))
        self.expect = (i, self.green_k[i] is not None)
        self.counts["ext_options"] += 1
        return self.option_at(i, spent, n_window)

    def deviates(self):
        """The program left the green the current option holds (a change started): a new option now."""
        from .sumo_env import traci
        if self.expect is None or not self.expect[1]:
            return False
        if traci.trafficlight.getPhase(self.plan.tls_id) != self.expect[0]:
            self.counts["ext_hold_cut"] += 1      # the green ended inside a hold window (gap-out / max-out)
            return True
        return False

    def state(self):
        from .sumo_env import traci
        return traci.trafficlight.getRedYellowGreenState(self.plan.tls_id)

    def summary(self):
        return dict(self.counts)


def push_button_program(add_text, plan, car_min=10.0, program_id="actuated_program"):
    """The repo's actuated program (add_actuated_*.xml text) with a pedestrian push button (program
    "actuated_pb", README Departures 32): (new XML text, info).

    Every actuated green that shows a walk (the through greens 0 and 7: crossings on the W and E legs,
    the N and S legs) gets variants appended to the program, one per proper subset S of its crossing
    links: the same state with the crossings outside S at red (don't walk). A variant with a walk keeps
    the green's minDur (20 s) and goes on to its flashing don't-walk; the no-walk variant (S empty) has
    minDur car_min and goes straight to the green's yellow (no flashing don't-walk to show). The phase
    before each such green (its all-red) gets next = the no-walk variant, so every through green STARTS
    with its crosswalks at don't walk; ActuatedPushButton then switches to the variant (or the original
    green, S = all) of the crossings with pedestrians waiting. maxDur, the order 0 -> 3 -> 4 -> 7, the
    clearances and SUMO's own detectors and gap-out are unchanged.

    info: walk[i] (crossing links of green i), default[i] (its no-walk variant), variant[(i, S)] (phase
    index for the walk on the crossing links S; S = all is i itself)."""
    root = ET.fromstring(add_text)
    tl = next(t for t in root.iter("tlLogic") if t.get("programID") == program_id)
    phases = [ph for ph in tl if ph.tag == "phase"]
    n = len(phases)
    crossing_links = sorted(plan.crossing_link.values())
    info = {"walk": {}, "default": {}, "variant": {}}
    new = []
    for i, ph in enumerate(phases):
        s = ph.get("state")
        walk = [lk for lk in crossing_links if lk < len(s) and s[lk] in "Gg"]
        if ph.get("minDur") is None or not walk:
            continue
        j = (i + 1) % n                                # the green's yellow (after its flashing don't-walk)
        while "y" not in phases[j].get("state"):
            j = (j + 1) % n
        for r in range(len(walk)):
            for sub in itertools.combinations(walk, r):
                S = frozenset(sub)
                state = "".join("r" if (k in walk and k not in S) else c for k, c in enumerate(s))
                attrs = {"duration": ph.get("duration"), "state": state, "maxDur": ph.get("maxDur"),
                         "minDur": ph.get("minDur") if S else f"{car_min:g}",
                         "next": str((i + 1) % n) if S else str(j)}
                info["variant"][(i, S)] = n + len(new)
                new.append(attrs)
        info["variant"][(i, frozenset(walk))] = i
        info["walk"][i] = walk
        info["default"][i] = info["variant"][(i, frozenset())]
        phases[(i - 1) % n].set("next", str(info["default"][i]))
    if phases[n - 1].get("next") is None:
        phases[n - 1].set("next", "0")                 # the appended variants must not follow it by index
    for attrs in new:
        ET.SubElement(tl, "phase", attrs)
    return ET.tostring(root, encoding="unicode"), info


class ActuatedPushButton:
    """Pedestrian push button on the repo's actuated program (program "actuated_pb", README Departures 32;
    the program from push_button_program, timed by SUMO). When a through green starts (always in its
    no-walk variant), the crossings it serves with pedestrians waiting (the repo's pedestrian_demand_current,
    as the dual-ring's and the HAC's calls) get their walk: the controller switches the program to that
    variant, which restarts the green with the program's 20 s minimum and its flashing don't-walk. With
    nobody waiting the green runs without a walk, from the car minimum (10 s), straight to its yellow.
    A pedestrian who arrives after the green has started waits for the next green serving their crossing
    (the fixed order brings it the next cycle)."""

    def __init__(self, plan, info):
        self.plan, self.info = plan, info
        self.green_of_default = {v: i for i, v in info["default"].items()}
        self.crossing_of_link = {lk: c for c, lk in plan.crossing_link.items()}
        self.prev = None
        self.counts = {"pb_greens": 0, "pb_no_walk": 0, "pb_partial_walk": 0, "pb_full_walk": 0}

    def choose(self, i, ped_counts):
        """Phase index for green i given the pedestrians waiting per crossing (None: stay without walk)."""
        called = frozenset(lk for lk in self.info["walk"][i] if ped_counts.get(self.crossing_of_link[lk], 0) > 0)
        self.counts["pb_greens"] += 1
        if not called:
            self.counts["pb_no_walk"] += 1
            return None
        self.counts["pb_full_walk" if len(called) == len(self.info["walk"][i]) else "pb_partial_walk"] += 1
        return self.info["variant"][(i, called)]

    def apply(self, env, network_state=None):
        from .sumo_env import traci
        tls = self.plan.tls_id
        ph = traci.trafficlight.getPhase(tls)
        if ph != self.prev and ph in self.green_of_default:     # a through green has just started, no walk
            counts = env.pedestrian_stats(network_state)[0] if network_state is not None else {}
            target = self.choose(self.green_of_default[ph], counts)
            if target is not None:
                traci.trafficlight.setPhase(tls, target)
                ph = target
        self.prev = ph

    def summary(self):
        return dict(self.counts)
