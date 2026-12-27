"""Phase A of Sec. 6.2: one SUMO episode driven by the upper and lower SACs.

Timeline of one upper decision (an "option" in the Options-Framework sense):

    decision -> [clearance, only if the phase changes] -> [head start (LPI / delayed_turn)]
             -> 5 s phase-pure window

The clearance is the scenario's (upper/signal_plan.py): Concurrent, flashing don't-walk 5 s
(phases that serve a crossing) + yellow 3 s + all-red 2 s; Exclusive, yellow 3 s, or 20 s
all-red after the all-walk phase. The upper transition spans the whole option and is
discounted by its duration (SMDP).
The window-end target s_ref is the world model's prediction for the end of the option.

Each SUMO step (HACController.step):
  (1) per-step lower rewards of last step's transitions
  (2) at an option boundary: window-end targets, upper transition, new decision (upper/decision.py),
      new s_ref from the world model (world_model/planner.py)
      then the step's signal is applied before anything reacts to it
  (3) S_lower for every CAV in the control zone (before the stop line; cfg.cav_release "exit":
      also up to L_exit past it). A CAV leaving the zone ends its lower episode and SUMO drives it.
  (4) store last step's lower transitions
  (5) lower SAC -> CBF-QP (safety/cbf.py) -> SUMO
  (6)-(7) phase timers and upper costs, (8) B_model frame, (9) SAC updates

Episode statistics (self.stats, turned into rates and means by finish(); README "Training log"):
counts and sums are gathered where the quantity is computed, so each one says what it measures
there. Logging only: nothing here changes what the agents see, do or learn.
"""
import time

import numpy as np

from .lower.reward import (goal_potential, lower_step_reward, packed_room, red_distance_credit, standstill_excess,
                           window_goal_reward)
from .lower.reference import reference_accel
from .lower.state import lower_obs
from .safety.cbf import (B_SPEED, BOUND_NAMES, CBFParams, can_stop, cbf_filter, floor_stop_distance, h_green,
                         h_stop, red_activation)
from .upper.decision import UpperDecisionMixin
from .upper.masking import PhaseTracker, gap_out_state
from .upper.option import Option
from .upper.reward import (new_delay_cost_terms, ped_wait_cost_rate, sample_pref_weights, upper_cost_terms,
                           wait_cost_rate, wait_priority_rate)
from .upper.signal_plan import GREEN, RED, YELLOW, char_code
from .upper.state import phase_demand
from .world_model.planner import WorldModelPlanner
from .world_model.rollout import TYPE_BIKE


# Per-barrier CBF counters (cbf.py BOUND_NAMES): safety interventions and infeasible steps by barrier,
# plus downward clips by the speed limit and upward clips by lb (see cbf_filter's info), and the
# size of the barrier corrections a_raw - a* (all barriers, and per barrier).
CBF_COUNTS = (tuple(f"cbf_interventions_{b}" for b in BOUND_NAMES[:B_SPEED])
              + tuple(f"cbf_infeasible_{b}" for b in BOUND_NAMES[:B_SPEED]) + ("cbf_speed_clips", "cbf_raised")
              + tuple(f"cbf_corr_{b}_sum" for b in BOUND_NAMES[:B_SPEED]))

# Logging thresholds (they only classify events; the controller does not use them).
CORR_MATERIAL = ((0.1, "cbf_interventions_gt01"), (0.5, "cbf_interventions_gt05"))  # barrier corrections > x m/s^2
HARD_BRAKE = -3.0          # commanded a* at or below this [m/s^2] is a hard-braking CAV-step
SATURATED = 0.99           # |tanh output| above this: the lower actor's action is at its range limit
GOAL_TOL = 2.0             # a CAV within this of its window-end target [m] reached it

# Checks of the safety proof's bounds (docs/safety_section_fixed.tex; README Departure 35), in the
# episode stats only. eps = b_max dt^2 / 8.
#   dilemma_commits_marginal     commits whose actuated stopping point was still before the line
#   committed_red_crossings      committed CAVs crossing their stop line during red (red_light_violations
#                                counts held / free CAVs only)
#   h_stop_below_eps_*           observed h_stop < -eps, with the same leader as last step or a new one
#   held_h0_below_bound          held CAVs observed with h0_red = d_stop - v^2/2b_max < d_s - eps (the bound
#                                under commit_rule "h_red"; "stop_point" holds such CAVs on purpose)
#   held_cannot_stop             held CAVs whose actuated stopping point is past the line (either rule)
PROOF_COUNTS = ("dilemma_commits_marginal", "committed_red_crossings", "h_stop_below_eps_same_leader",
                "h_stop_below_eps_new_leader", "held_h0_below_bound", "held_cannot_stop")

# Episode statistics added for the training log, all summed over the episode (finish() divides).
EXTRA_COUNTS = (
    # CBF: correction size and material interventions (step 5)
    "cbf_corr_sum", "cbf_corr2_sum", "cbf_interventions_gt01", "cbf_interventions_gt05",
    # barrier margins of the observed state (step 3): headway h_green < 0, and red-active CAVs
    # that could not stop before the line even at b_max; dilemma-zone commits at yellow onset
    "lead_steps", "h_green_neg_steps", "h_green_neg_depth_sum", "red_active_steps", "red_cannot_stop_steps",
    "dilemma_commits",
    # driving: hard braking and jerk of the commanded a*; raw actions of the policy (not warm-up)
    "hard_brake_steps", "jerk_abs_sum", "jerk_count", "lower_random_steps", "a_raw_sum", "a_raw_sq_sum",
    "a_raw_saturated",
    # lower reward by term, as signed contributions (lower/reward.py); r_lower_sum = their sum
    # + red_credit_sum when cfg.red_distance_credit
    "r_lower_energy_sum", "r_lower_distance_sum", "r_lower_intervention_sum", "r_lower_headway_sum",
    "r_lower_goal_sum", "r_lower_standstill_sum", "r_lower_closing_sum", "r_lower_halt_sum", "halts_short",
    # CAVs standing without right-of-way (step 1, lower/reward.py standstill_excess): steps, steps
    # with room past what a stopped queue needs, and that room summed [m], counted with w_stand = 0 too
    "stand_red_steps", "stand_gap_steps", "stand_excess_sum",
    # who had the last word on each controlled step's acceleration (step 1): the CBF lowered the
    # policy's action and SUMO took it as given; SUMO braked harder than the CBF's command (> 0.3 m/s^2,
    # as sumo_overrides), with or without a CBF correction first; out of last_word_steps
    "last_word_steps", "last_word_cbf", "last_word_sumo", "last_word_sumo_after_cbf",
    # window-end targets (step 2)
    "goal_overshoot_sum", "goal_reached",
    # upper reward by term (upper/decision.py _finish_option): cost integrals and penalties
    "upper_cost_veh", "upper_cost_ped", "upper_cost_bike", "upper_cost_wait", "upper_cost_wait_prio", "upper_cost_ped_wait",
    "upper_switch_penalty", "upper_cbf_penalty",
    # longest current pedestrian wait at a served crossing [s] (a maximum, not a sum)
    "ped_wait_max_now",
    # how each phase was chosen (masked_decisions counts the forced ones)
    "decisions_policy", "decisions_random",
    # compute time of a decision (phase choice + world-model targets) and of a lower step (actor + CBF)
    "upper_decision_ms_sum", "upper_decision_ms_max", "upper_decision_count", "lower_act_ms_sum",
    "lower_act_ms_max", "lower_act_count",
    # world model, scored at each option's end against what SUMO did (_score_wm_prediction)
    "wm_pos_err_hdv_sum", "wm_pos_err2_hdv_sum", "wm_pos_n_hdv", "wm_pos_err_bike_sum", "wm_pos_err2_bike_sum",
    "wm_pos_n_bike", "wm_queue_err_sum", "wm_queue_abs_err_sum", "wm_queue_n", "wm_pred_options",
    # the same for cyclists in car lanes (shared with CAVs) and in bike lanes
    "wm_pos_err_bike_shared_sum", "wm_pos_err2_bike_shared_sum", "wm_pos_n_bike_shared",
    "wm_pos_err_bike_lane_sum", "wm_pos_err2_bike_lane_sum", "wm_pos_n_bike_lane",
    # phase prediction (planner._plan_sequence) scored against the phases then chosen: the phase
    # predicted for the next window (2) and the one after (3), against holding the current phase;
    # and the pedestrians predicted to wait at each served crossing at the next decision
    "phase_pred2_n", "phase_pred2_hit", "phase_hold2_hit", "phase_pred3_n", "phase_pred3_hit", "phase_hold3_hit",
    "ped_pred_n", "ped_pred_abs_err_sum", "ped_pred_err_sum", "ped_pred_actual_sum",
)


class HACController(UpperDecisionMixin, WorldModelPlanner):
    def __init__(self, cfg, plan, lower, upper, world_model, training=True, episode=0, model_buffer=None,
                 teacher=None, record_upper=False, drive_cavs=True, signal_source=None):
        self.cfg, self.plan = cfg, plan
        self.lower, self.upper, self.wm = lower, upper, world_model
        self.training, self.episode = training, episode
        self.model_buffer = model_buffer
        # teacher: picks the phase instead of the upper SAC (upper/mpc_teacher.py).
        # record_upper: keep every upper transition in demo_rows (with how its phase was chosen).
        # drive_cavs False: no CAV is controlled; SUMO drives them with the car following of the
        # human-driven cars (the same vType), and steps (1)-(5) have nobody to act on
        # (record_mpc_upper.py --cav-driving sumo).
        self.teacher = teacher
        self.drive_cavs = drive_cavs
        # signal_source: someone else times the signal (hrl/env/baseline.py SumoProgramSignal, program
        # "actuated_cav", README Departures 31). The controller never sets it; each option is the source's
        # committed plan (its option(), replaced when deviates()), and the CBF sees the source's state.
        self.signal_source = signal_source
        if cfg.cav_release not in ("stop_line", "exit"):
            raise ValueError(f"cav_release must be 'stop_line' or 'exit', not {cfg.cav_release!r}")
        self.demo_rows = [] if record_upper else None
        self._choice = (-1, "policy")
        self._network_state = None
        self.cbf = CBFParams.from_config(cfg)
        self.n_window = int(round(cfg.window / cfg.dt))
        self.tau_norm = plan.max_transition_seconds + cfg.window    # longest option [s]
        self.tracker = PhaseTracker(cfg, plan)
        self.option = None
        self.pending = {}            # vid -> data of the lower transition started last step
        self.committed = set()       # CAVs that could not stop at yellow onset (h_red inactive)
        self.held = set()            # CAVs the red barrier has held since their light was last green
        self.weights = (cfg.alpha, cfg.beta, cfg.gamma_bike)
        if cfg.preference_conditioned and training:      # README Departures 29
            w = sample_pref_weights(cfg, 1)[0]
            self.weights = (float(w[0]), float(w[1]), float(w[2]))
        self.step_count = 0
        self.decisions = 0
        self.stats = {k: 0.0 for k in (
            "lower_steps", "cbf_interventions", "cbf_infeasible", "red_infeasible", "red_light_violations",
            "sumo_overrides", "min_gap", "r_lower_sum", "r_upper_sum", "upper_decisions", "phase_changes",
            "goal_shortfall_sum", "goal_count", "masked_decisions", "gap_below_d0_new_leader",
            "gap_below_d0_same_leader", "sumo_overrides_stopline", "sumo_overrides_junction",
            "sumo_overrides_other", "nonfinite_transitions", "red_credit_sum", "red_uncredited_sum",
            "shaping_sum", "max_green_outs", "gap_outs", "upper_nonfinite_rows", "wm_nonfinite_targets",
            # longest current waiting time seen on a car lane before the line [s] (a maximum, not a sum)
            "veh_wait_max") + CBF_COUNTS
            + EXTRA_COUNTS + PROOF_COUNTS}
        self.stats["min_gap"] = np.inf
        self._last_cost = (0.0, 0.0, 0.0)
        self._last_wait = 0.0
        self._last_ped_wait = 0.0
        self._last_prio = 0.0
        self._lane_wait = np.zeros(len(plan.lane_ids))   # each car lane's longest current wait [s]
        self._ped_wait = {}          # each crossing's longest current pedestrian wait [s]
        self._ped_forecast = None    # pedestrian arrivals per crossing and coming 5 s step (cfg.wm_ped_forecast)
        self._seq_pred = None        # this decision's phase prediction (planner._plan_sequence)
        self._pred_hist = []         # the last two decisions' _seq_pred
        self.losses = {}             # value of each SAC diagnostic at the episode's last update
        self._loss_sum, self._loss_n = {}, {}    # their sums and counts over the episode's updates
        self.wm_pred = None          # the current option's world-model prediction (planner.compute_targets)
        self.violation_log = []
        self._prev_state_string = None
        self._prev_leader = {}
        self._new_leader = {}

    def _red_credit(self, vid):
        """Window-end credit (lower/reward.py red_distance_credit) of vid in the current option,
        paid once: at the option's end, or at the CAV's last transition if that comes first.
        Counted in the stats either way; added to the reward only with cfg.red_distance_credit."""
        opt = self.option
        if opt is None or vid not in opt.red_caps:
            return 0.0
        cap, dist = opt.red_caps.pop(vid), opt.red_dist.pop(vid, 0.0)
        credit = float(red_distance_credit(np.array([dist]), np.array([cap]))[0])
        self.stats["red_credit_sum"] += credit
        self.stats["red_uncredited_sum"] += dist - credit
        return credit if self.cfg.red_distance_credit else 0.0

    def _record_losses(self, diag):
        """Keep one SAC update's diagnostics (losses, Q means, entropy, alpha): the last value and
        the episode's sum, so finish() logs episode means (alpha: its value after the last update)."""
        self.losses.update(diag)
        for k, val in diag.items():
            self._loss_sum[k] = self._loss_sum.get(k, 0.0) + val
            self._loss_n[k] = self._loss_n.get(k, 0) + 1

    def _score_wm_prediction(self, obs, q, teleported):
        """Score the ending option's world-model prediction against the SUMO state at its end.

        Position error (predicted - observed x, so > 0 = the model expected the road user further
        on) of every HDV and cyclist still tracked and not teleported, and the error of each car
        lane's predicted halting count against q (halting road users before the line). The
        rollout has no arrivals, so the halting count error is expected to lean negative."""
        pred, s = self.wm_pred, self.stats
        for vid, (x_pred, vtype, in_bike_lane) in pred["x"].items():
            i = obs["index"].get(vid)
            if i is None or vid in teleported:
                continue
            groups = ("bike", "bike_lane" if in_bike_lane else "bike_shared") if vtype == TYPE_BIKE else ("hdv",)
            e = x_pred - float(obs["x"][i])
            for g in groups:
                s[f"wm_pos_err_{g}_sum"] += e
                s[f"wm_pos_err2_{g}_sum"] += e * e
                s[f"wm_pos_n_{g}"] += 1
        e = pred["halting"] - np.asarray(q, float)
        s["wm_queue_err_sum"] += float(e.sum())
        s["wm_queue_abs_err_sum"] += float(np.abs(e).sum())
        s["wm_queue_n"] += len(e)
        s["wm_pred_options"] += 1

    def _log_action(self, zone_ids, a_raw, a_star, info, warmup, prev_pending, ms):
        """Step (5) statistics besides the CBF counts: size of the barrier corrections, hard
        braking and jerk of the commanded a*, the policy's raw actions (warm-up random actions
        are counted apart) and the compute time of actor + CBF for this step."""
        s, dt = self.stats, self.cfg.dt
        corr, barrier = info["correction"], info["intervened"]
        s["cbf_corr_sum"] += float(corr[barrier].sum())
        s["cbf_corr2_sum"] += float((corr ** 2).sum())        # the corr2 the upper level is charged
        for b, name in enumerate(BOUND_NAMES[:B_SPEED]):
            s[f"cbf_corr_{name}_sum"] += float(corr[barrier & (info["binding"] == b)].sum())
        for thr, key in CORR_MATERIAL:
            s[key] += int((barrier & (corr > thr)).sum())
        s["hard_brake_steps"] += int((a_star <= HARD_BRAKE).sum())
        for m, vid in enumerate(zone_ids):
            if vid in prev_pending:
                s["jerk_abs_sum"] += abs(float(a_star[m]) - prev_pending[vid]["a_star"]) / dt
                s["jerk_count"] += 1
        if warmup:
            s["lower_random_steps"] += len(zone_ids)
        else:
            lo = self.lower      # back to the tanh output y (lower/sac.py _to_accel) of the SAC's own output
            a_pol = getattr(self, "_a_pol", a_raw)
            y = np.where(a_pol < lo.a_center, (a_pol - lo.a_center) / lo.a_neg, (a_pol - lo.a_center) / lo.a_pos)
            s["a_raw_sum"] += float(a_raw.sum())
            s["a_raw_sq_sum"] += float((a_raw ** 2).sum())
            s["a_raw_saturated"] += int((np.abs(y) > SATURATED).sum())
        s["lower_act_ms_sum"] += ms
        s["lower_act_ms_max"] = max(s["lower_act_ms_max"], ms)
        s["lower_act_count"] += 1

    def _add_upper_cost(self, opt, cost, wait=0.0, ped_wait=0.0, prio=0.0):
        """Add one step of the per-second upper cost terms (veh, ped, bike), of the car-lane and
        pedestrian starvation charges (upper/reward.py wait_cost_rate, ped_wait_cost_rate) and of the
        waiting-time priority (wait_priority_rate) to option opt."""
        veh, ped, bike = cost
        self._last_cost = (veh, ped, bike)
        self._last_wait = wait
        self._last_ped_wait = ped_wait
        self._last_prio = prio
        dt = self.cfg.dt
        opt.veh_int += veh * dt
        opt.ped_int += ped * dt
        opt.bike_int += bike * dt
        opt.wait_int += wait * dt
        opt.ped_wait_int += ped_wait * dt
        opt.prio_int += prio * dt

    def _zone(self, obs):
        """Indices of RL-controlled CAVs: within control_range before the line, and with
        cav_release "exit" also those crossed (still tracked, so < L_exit past the line).
        Empty when SUMO drives the CAVs (drive_cavs False)."""
        if not self.drive_cavs:
            return []
        x = obs["x"]
        past = self.cfg.cav_release == "exit"
        return [i for i in range(len(obs["ids"]))
                if obs["is_cav"][i] and -x[i] <= self.cfg.control_range and (x[i] < 0 or past)]

    def step(self, env, network_state):
        cfg, dt = self.cfg, self.cfg.dt
        self._network_state = network_state
        obs = env.observe()
        ped_counts, ped_delays, ped_gained, self._ped_wait = env.pedestrian_stats(network_state)
        self._ped_forecast = env.pedestrian_forecast(network_state) if cfg.wm_ped_forecast else None
        q, n_lane, d_lane, vlane = env.lane_stats(obs)
        bq, bn, bd = env.bike_stats(obs)
        zone = self._zone(obs)
        zone_ids = [obs["ids"][i] for i in zone]
        wait_rate, wait_max, self._lane_wait = wait_cost_rate(cfg, obs["lane"], obs["x"], obs["wait"],
                                                              len(self.plan.lane_ids))
        self.stats["veh_wait_max"] = max(self.stats["veh_wait_max"], wait_max)
        prio_rate = wait_priority_rate(cfg, n_lane, d_lane)     # README Departures 27, in the vehicle share
        self.stats["upper_cost_wait_prio"] += prio_rate * dt
        ped_wait_rate, ped_wait_now = ped_wait_cost_rate(cfg, self._ped_wait, self.plan.served_crossings)
        if cfg.ped_wait_slope <= 0:            # README Departures 17: off
            ped_wait_rate = 0.0
        self.stats["ped_wait_max_now"] = max(self.stats["ped_wait_max_now"], ped_wait_now)
        has, gap, vl, al = env.leaders(obs, zone_ids)
        lead = {vid: (has[n], gap[n], vl[n], al[n]) for n, vid in enumerate(zone_ids)}
        if len(gap) and has.any():
            self.stats["min_gap"] = min(self.stats["min_gap"], float(gap[has].min()))
        # Gaps below d_0: a new leader this step (lane-change cut-in, or a merge after the
        # junction) is outside what a longitudinal barrier can prevent; same-leader events are not.
        leader_ids = dict(zip(zone_ids, env.last_leader_ids))
        for n_, vid in enumerate(zone_ids):
            if has[n_] and gap[n_] < cfg.d_0 - 1e-6:
                key = "gap_below_d0_new_leader" if self._prev_leader.get(vid) != leader_ids[vid] else "gap_below_d0_same_leader"
                self.stats[key] += 1
        self._new_leader = {vid: self._prev_leader.get(vid) != leader_ids[vid] for vid in zone_ids}
        self._prev_leader = leader_ids

        # (1) per-step reward of last step's transitions
        rewards, terminal = {}, {}
        for vid, p in self.pending.items():
            if vid in obs["index"] and vid in lead:
                i = obs["index"][vid]
                odo, v_next, x_next = obs["odo"][i], obs["v"][i], obs["x"][i]
                hl, g_next = lead[vid][0], lead[vid][1]
                terminal[vid] = False
            elif vid in obs["exited_kin"]:
                k = obs["exited_kin"][vid]
                odo, v_next, x_next, hl, g_next = k["odo"], k["v"], k["x"], False, np.inf
                terminal[vid] = True
            elif vid in obs["index"]:   # still tracked but out of the zone: crossed the stop line
                i = obs["index"][vid]   # (cav_release "stop_line"); its run ends, SUMO drives it on
                odo, v_next, x_next, hl, g_next = obs["odo"][i], obs["v"][i], obs["x"][i], False, np.inf
                terminal[vid] = True
            else:   # vanished: use the commanded kinematics
                a_s = max(p["a_star"], -p["v"] / dt)
                odo = p["odo"] + p["v"] * dt + 0.5 * a_s * dt * dt
                v_next, x_next, hl, g_next = max(0.0, p["v"] + a_s * dt), p["x"] + odo - p["odo"], False, np.inf
                terminal[vid] = True
            a_meas = (v_next - p["v"]) / dt
            overridden = abs(a_meas - p["a_star"]) > 0.3 and a_meas < p["a_star"]
            self.stats["last_word_steps"] += 1
            if overridden:
                self.stats["last_word_sumo"] += 1
                self.stats["last_word_sumo_after_cbf"] += int(p.get("cbf_lowered", False))
            elif p.get("cbf_lowered", False):
                self.stats["last_word_cbf"] += 1
            if overridden:
                self.stats["sumo_overrides"] += 1
                if p["red_active"] and -p["x"] < 5.0:
                    self.stats["sumo_overrides_stopline"] += 1
                elif p["x"] >= 0 or p["permitted"]:
                    self.stats["sumo_overrides_junction"] += 1      # yielding inside the junction / permitted turn
                else:
                    self.stats["sumo_overrides_other"] += 1
            if p["x"] < 0 <= x_next and p.get("red_committed") and vid not in env.teleported:
                self.stats["committed_red_crossings"] += 1
            if p["x"] < 0 <= x_next and p["red"] and vid not in env.teleported:
                self.stats["red_light_violations"] += 1
                if len(self.violation_log) < 50:
                    self.violation_log.append({"vid": vid, "link": p["link"], "state": p["state"],
                                               "prev_state": p["prev_state"], "d_stop": -p["x"], "v": p["v"],
                                               "a_raw": p["a_raw"], "a_star": p["a_star"], "red_active": p["red_active"]})
            r, parts = lower_step_reward(cfg, is_ev=np.array([p["is_ev"]]), v=np.array([p["v"]]), a=np.array([a_meas]),
                                         dist=np.array([odo - p["odo"]]), gated=np.array([p["gated"]]),
                                         a_raw=np.array([p["a_raw"]]), a_star=np.array([p["a_star"]]),
                                         gap_next=np.array([g_next]), v_next=np.array([v_next]),
                                         has_lead_next=np.array([hl]), d_stop_next=np.array([-x_next]),
                                         room=np.array([p.get("room", 0.0)]))
            rewards[vid] = float(r[0])
            if np.isfinite(rewards[vid]):       # as r_lower_sum, which skips non-finite rewards
                for term, sign in (("energy", -1), ("distance", 1), ("intervention", -1), ("headway", -1),
                                   ("standstill", -1), ("closing", 1), ("halt", -1)):
                    self.stats[f"r_lower_{term}_sum"] += sign * float(parts[term][0])
                self.stats["halts_short"] += int(parts["halt"][0] > 0)    # README Departures 25
            if not p["gated"] and v_next < cfg.v_stand and x_next < 0:
                ex = float(standstill_excess(cfg, gated=np.array([False]), v_next=np.array([v_next]),
                                             gap_next=np.array([g_next]), has_lead_next=np.array([hl]),
                                             d_stop_next=np.array([-x_next]))[0])
                self.stats["stand_red_steps"] += 1
                self.stats["stand_gap_steps"] += int(ex > 0)
                self.stats["stand_excess_sum"] += ex
            if not p["gated"] and vid in self.option.red_caps:     # meters without right-of-way
                # metres already paid as closing pay (cfg.w_close) leave the window-end red credit
                paid = float(parts["closing"][0]) / cfg.w_close if cfg.w_close > 0 else 0.0
                self.option.red_dist[vid] = self.option.red_dist.get(vid, 0.0) + (odo - p["odo"]) - paid
            if terminal[vid]:
                rewards[vid] += self._red_credit(vid)
            p["end"] = (odo, v_next, hl, g_next)

        # Upper cost, "new": the delay gained in the step that just ended, charged to the option
        # in force during it, before (2) can close that option.
        if cfg.upper_delay_charge == "new" and self.option is not None:
            lane_rate, bike_rate = env.new_delay_rates(obs)
            self._add_upper_cost(self.option, new_delay_cost_terms(
                lane_rate, [ped_gained[c] for c in self.plan.crossing_ids], bike_rate), wait_rate, ped_wait_rate,
                prio_rate)

        # (2) option boundary: window-end targets, upper transition, new decision
        if (self.option is None or self.option.done
                or (self.signal_source is not None and self.signal_source.deviates())):
            if self.option is not None:
                for vid, s_ref in self.option.targets.items():
                    if vid in self.pending:
                        odo, v_end, hl, g_end = self.pending[vid]["end"]
                        rg, short = window_goal_reward(cfg, s_ref=np.array([s_ref]), s_ego=np.array([odo]),
                                                       gap=np.array([g_end]), v_ego=np.array([v_end]),
                                                       has_lead=np.array([hl]))
                        rewards[vid] += float(rg[0]) + self._red_credit(vid)
                        self.stats["goal_shortfall_sum"] += float(short[0])
                        self.stats["goal_count"] += 1
                        self.stats["r_lower_goal_sum"] += float(rg[0])
                        over = max(0.0, odo - s_ref)    # past s_ref (the shortfall is one-sided)
                        self.stats["goal_overshoot_sum"] += over
                        self.stats["goal_reached"] += int(short[0] <= GOAL_TOL and over <= GOAL_TOL)
                if self.wm_pred is not None:
                    self._score_wm_prediction(obs, q, env.teleported)
            pdem = None
            if cfg.upper_state_phase_demand:      # README Departures 24
                before = obs["x"] < 0
                pdem = phase_demand(cfg, self.plan, link=obs["link"][before], v=obs["v"][before],
                                    bike=obs["is_bike"][before], ped_counts=ped_counts, lane_wait=self._lane_wait,
                                    ped_wait=self._ped_wait, extra_bikes=env.junction_cyclist_links())
            s_up = self._upper_state(self.tracker, q, n_lane, d_lane, vlane, ped_counts, ped_delays, bq, bn, bd,
                                     lane_wait=self._lane_wait, ped_wait=self._ped_wait, phase_dem=pdem)
            self.tracker.gap_block = False
            if cfg.gap_out > 0 and self.tracker.started and self.tracker.empty_s >= cfg.gap_out:   # Departures 26
                before = obs["x"] < 0
                _, waiting = gap_out_state(cfg, self.plan, self.tracker.k, link=obs["link"][before],
                                           dist=-obs["x"][before], v=obs["v"][before], ped_counts=ped_counts,
                                           extra_bikes=env.junction_cyclist_links())
                self.tracker.gap_block = waiting
            mask = self.tracker.mask()
            if self.tracker.maxed_out and mask[self.tracker.k] == 0:    # cfg.max_green forces a change
                self.stats["max_green_outs"] += 1
            elif self.tracker.gap_block and not self.tracker.forced_hold:
                self.stats["gap_outs"] += 1
            self._finish_option(s_up, mask, done=False)
            # Decision time: what a deployed controller computes per decision (phase choice and the
            # world-model targets), without the transition storage and SAC updates above.
            t_dec = time.perf_counter()
            if self.signal_source is None:
                k = self._select_phase(s_up, mask, obs, ped_counts, ped_delays)
            else:                    # README Departures 31: the source's committed plan
                k, ext_sched, ext_clear = self.signal_source.option(self.n_window)
                self._choice = (-1, "external")
            self._score_phase_prediction(k, ped_counts)
            src = self._choice[1]
            if src != "forced":      # forced choices are masked_decisions; a teacher adds its own sources
                self.stats[f"decisions_{src}"] = self.stats.get(f"decisions_{src}", 0) + 1
            sched, n_clear = (self.plan.option_schedule(self.tracker.k, k, self.n_window) if self.signal_source is None
                              else (ext_sched, ext_clear))
            if n_clear:
                self.stats["phase_changes"] += 1
            self.option = Option(k=k, schedule=sched, n_clear=n_clear, s_upper=s_up, mask=mask,
                                 teacher_k=self._choice[0], source=self._choice[1])
            self._seq_pred = None
            self._green_at = {}
            self.option.targets, self.option.red_caps = self.compute_targets(obs, ped_counts, ped_delays, k, sched,
                                                                             n_clear, zone)
            self.option.green_at = self._green_at
            ms = (time.perf_counter() - t_dec) * 1000.0
            self._pred_hist = (self._pred_hist + [self._seq_pred])[-2:]     # for _score_phase_prediction
            self.stats["upper_decision_ms_sum"] += ms
            self.stats["upper_decision_ms_max"] = max(self.stats["upper_decision_ms_max"], ms)
            self.stats["upper_decision_count"] += 1
        opt = self.option

        # Apply this step's signal before anything reacts to it, and use the state in force
        # during the coming step for the CBF, the gating m_t, the violation check and B_model.
        idx = opt.schedule[opt.ptr]
        if self.signal_source is None:
            env.set_phase(idx)
            env.bike_lane_change_control(idx)
            state_now = self.plan.all_states[idx]
        else:                        # the source's own state (SUMO's program), as last set
            state_now = self.signal_source.state()
        obs["code"] = np.array([char_code(state_now[lk]) if lk >= 0 else GREEN for lk in obs["link"]], np.int64)
        obs["state_string"] = state_now

        # (3) lower states for zone CAVs
        n = len(zone)
        x = obs["x"][zone]
        v = obs["v"][zone]
        code = obs["code"][zone]
        links = obs["link"][zone]
        crossed = x >= 0
        d_stop = -x
        stoppable = can_stop(d_stop, v, self.cbf)
        committed_before = set(self.committed)
        committed, red_active = red_activation(zone_ids, crossed, code == GREEN, code == YELLOW, stoppable,
                                               self.committed, self.held)
        new_commits = self.committed - committed_before
        self.stats["dilemma_commits"] += len(new_commits)
        if new_commits:
            nc = np.array([vid in new_commits for vid in zone_ids], bool)
            self.stats["dilemma_commits_marginal"] += int((d_stop[nc] - floor_stop_distance(v[nc], self.cbf) >= 0).sum())
        gated = crossed | (code == GREEN) | ((code == YELLOW) & committed)
        tau_win = (len(opt.schedule) - opt.ptr) * dt
        g_next = np.array([crossed[m] or self.plan.link_green_in_phase(opt.k, int(links[m])) for m in range(n)], float)
        u_goal = np.array([vid in opt.targets for vid in zone_ids], float)
        ds_ref = np.array([opt.targets[vid] - obs["odo"][i] if vid in opt.targets else 0.0
                           for vid, i in zip(zone_ids, zone)])
        is_ev = obs["is_ev"][zone]
        hl = np.array([lead[vid][0] for vid in zone_ids], bool)
        gp = np.array([lead[vid][1] for vid in zone_ids], float)
        vlp = np.array([lead[vid][2] for vid in zone_ids], float)
        alp = np.array([lead[vid][3] for vid in zone_ids], float)
        # Barrier margins of the observed state, before this step's action: headway h_green < 0
        # (gap below tau_h v + d_0; a cut-in counts too), and red-active CAVs that could not stop
        # before the line even braking at b_max (d_stop < v^2 / 2 b_max).
        if hl.any():
            hg = h_green(gp[hl], v[hl], self.cbf)
            self.stats["lead_steps"] += int(hl.sum())
            self.stats["h_green_neg_steps"] += int((hg < -1e-6).sum())
            self.stats["h_green_neg_depth_sum"] += float(np.maximum(0.0, -hg).sum())
        eps = self.cbf.b_max * dt ** 2 / 8
        if hl.any():
            low = h_stop(gp[hl], v[hl], vlp[hl], self.cbf) < -eps - 1e-6
            newl = np.array([self._new_leader.get(vid, True) for vid, h in zip(zone_ids, hl) if h], bool)
            self.stats["h_stop_below_eps_new_leader"] += int((low & newl).sum())
            self.stats["h_stop_below_eps_same_leader"] += int((low & ~newl).sum())
        if red_active.any():
            ra = red_active
            self.stats["red_active_steps"] += int(ra.sum())
            self.stats["red_cannot_stop_steps"] += int((d_stop[ra] < v[ra] ** 2 / (2 * self.cbf.b_max)).sum())
            h0 = d_stop[ra] - v[ra] ** 2 / (2 * self.cbf.b_max)
            self.stats["held_h0_below_bound"] += int((h0 < self.cbf.d_s - eps - 1e-6).sum())
            self.stats["held_cannot_stop"] += int((d_stop[ra] - floor_stop_distance(v[ra], self.cbf) < -1e-6).sum())
        # lower_action_range "residual" (README Departures 22): the reference driver's acceleration, the
        # base the policy's correction is added to and one more input of S_lower
        residual = self.lower.action_range == "residual"
        a_ref = None
        if residual:
            t_green = np.array([opt.green_at.get(vid, np.nan) - opt.ptr * dt for vid in zone_ids], float)
            a_ref = reference_accel(cfg, v=v, d_stop=d_stop, has_lead=hl, gap=gp, v_lead=vlp, red_active=red_active,
                                    t_to_green=t_green)
        vec = lower_obs(cfg, n_phases=self.plan.n_phases, tau_norm=self.tau_norm, d_stop=d_stop, v=v, gap=gp,
                        has_lead=hl, v_lead=vlp, a_lead=alp, phase_k=opt.k, tau_win=tau_win,
                        g_lane=gated.astype(float), u_goal=u_goal, ds_ref=ds_ref, is_ev=is_ev, g_next=g_next,
                        a_ref=a_ref)
        phi = goal_potential(cfg, u_goal=u_goal, ds_ref=ds_ref, v_ego=v, tau_win=tau_win) if n else np.zeros(0)

        # (4) store last step's transitions. One non-finite reward or state in B_lower turns the
        # SAC's weights into NaN at its next update, for good, so such a transition is dropped
        # and counted (nonfinite_transitions) instead of stored.
        if self.training and self.pending:
            S, A, R, S2, D = [], [], [], [], []
            for vid, p in self.pending.items():
                r = rewards[vid]
                done = terminal[vid] or vid not in zone_ids
                if cfg.potential_shaping:
                    phi2 = 0.0 if done else phi[zone_ids.index(vid)]
                    shaping = cfg.gamma_lo * phi2 - p["phi"]
                    r += shaping
                    self.stats["shaping_sum"] += shaping
                s2 = p["vec"] if done else vec[zone_ids.index(vid)]
                if not (np.isfinite(r) and np.isfinite(p["vec"]).all() and np.isfinite(s2).all()):
                    self.stats["nonfinite_transitions"] += 1
                    continue
                S.append(p["vec"]); A.append([p["a_pol"]]); R.append(r)    # the SAC's own output
                S2.append(s2); D.append(float(done))
            if S:
                self.lower.buffer.add_batch(s=S, a=A, r=R, s2=S2, done=D)
        self.stats["r_lower_sum"] += sum(r for r in rewards.values() if np.isfinite(r))
        # Back to SUMO: road users that left tracking, and CAVs that left the zone (with
        # cav_release "stop_line", those that crossed the stop line this step).
        in_zone = set(zone_ids)
        for vid in set(obs["exited"]) | {c for c in env.controlled if c not in in_zone}:
            env.release(vid)
            self.committed.discard(vid)
            self.held.discard(vid)

        # (5) act: lower SAC -> CBF-QP -> SUMO
        prev_pending, self.pending = self.pending, {}
        if n:
            t_act = time.perf_counter()
            # random CAV actions while B_lower fills, unless the run starts from a trained policy (init_from)
            warmup = (self.training and not cfg.init_from
                      and self.lower.buffer.size < cfg.lower_warmup_transitions)
            if warmup:
                a_pol = self.lower.random_action(n)
            else:
                a_pol = self.lower.act(vec, deterministic=not self.training)
            # a_pol: the SAC's output, stored in B_lower; a_raw: the acceleration it asks for (with
            # "residual" the correction added to the reference driver's), filtered by the CBF
            a_raw = np.clip(a_ref + a_pol, cfg.a_min, cfg.a_max) if residual else a_pol
            self._a_pol = a_pol
            a_star, info = cbf_filter(a_raw, v, d_stop, red_active, hl, gp, vlp, alp, self.cbf)
            self._log_action(zone_ids, a_raw, a_star, info, warmup, prev_pending,
                             (time.perf_counter() - t_act) * 1000.0)
            env.command_accelerations(zone_ids, a_star, v)
            opt.corr2 += float((info["correction"] ** 2).sum())
            self.stats["lower_steps"] += n
            self.stats["cbf_interventions"] += int(info["intervened"].sum())
            self.stats["cbf_infeasible"] += int(info["infeasible"].sum())
            self.stats["red_infeasible"] += int(info["red_infeasible"].sum())
            for b, name in enumerate(BOUND_NAMES[:B_SPEED]):
                self.stats[f"cbf_interventions_{name}"] += int((info["intervened"] & (info["binding"] == b)).sum())
                self.stats[f"cbf_infeasible_{name}"] += int(info[f"infeasible_{name}"].sum())
            self.stats["cbf_speed_clips"] += int(info["speed_clipped"].sum())
            self.stats["cbf_raised"] += int(info["raised"].sum())
            for m, vid in enumerate(zone_ids):
                i = zone[m]
                self.pending[vid] = {"vec": vec[m], "a_raw": float(a_raw[m]), "a_pol": float(a_pol[m]),
                                     "a_star": float(a_star[m]),
                                     "v": float(v[m]), "odo": float(obs["odo"][i]), "x": float(x[m]),
                                     "gated": bool(gated[m]), "is_ev": bool(is_ev[m]),
                                     "red": bool(code[m] == RED and not crossed[m] and not committed[m]),
                                     "red_committed": bool(code[m] == RED and not crossed[m] and committed[m]),
                                     "phi": float(phi[m]), "link": int(links[m]), "red_active": bool(red_active[m]),
                                     "permitted": bool(links[m] >= 0 and state_now[int(links[m])] == "g"),
                                     "cbf_lowered": bool(info["intervened"][m]),
                                     "room": float(packed_room(cfg, gap=np.array([gp[m]]), has_lead=np.array([hl[m]]),
                                                               d_stop=np.array([d_stop[m]]))[0]),
                                     "state": obs["state_string"], "prev_state": self._prev_state_string}

        self._prev_state_string = obs["state_string"]

        # (6) phase timers for this step (the signal itself was applied above)
        if opt.ptr == opt.n_clear:
            self.tracker.begin_green(opt.k, ped_counts)
        self.tracker.advance(dt, opt.ptr >= opt.n_clear)
        if cfg.gap_out > 0 and opt.ptr >= opt.n_clear:     # empty-green timer (README Departures 26)
            before = obs["x"] < 0
            served, _ = gap_out_state(cfg, self.plan, opt.k, link=obs["link"][before], dist=-obs["x"][before],
                                      v=obs["v"][before], ped_counts=ped_counts,
                                      extra_bikes=env.junction_cyclist_links())
            self.tracker.note_service(dt, served)
        opt.ptr += 1

        # (7) upper cost accumulated over the option: all the delay built up so far, charged
        # from now to the next step ("accumulated"; "new" was charged before (2))
        if cfg.upper_delay_charge != "new":
            crossings = self.plan.crossing_ids
            self._add_upper_cost(opt, upper_cost_terms(n_lane, d_lane, [ped_counts[c] for c in crossings],
                                                       [ped_delays[c] for c in crossings], bn, bd), wait_rate,
                                 ped_wait_rate, prio_rate)

        # (8) B_model frame
        if self.model_buffer is not None:
            self.model_buffer.add_frame(obs["ids"], obs["lane"], obs["x"], obs["v"], obs["L"], env.frame_types(obs),
                                        obs["code"], obs["delay"], link=obs["link"], state=obs["state_string"],
                                        peds=ped_counts)

        # (9) updates (Phase B, interleaved)
        self.step_count += 1
        if (self.training and self.step_count % cfg.lower_update_every == 0
                and self.lower.buffer.size >= max(cfg.batch_lower, cfg.lower_warmup_transitions)):
            for _ in range(cfg.lower_updates_per):
                self._record_losses(self.lower.update(cfg.batch_lower))

    def finish(self, env):
        """End of simulation. Open transitions are truncations: no next state was observed, so
        they are dropped rather than stored as terminal (every stored transition bootstraps
        unless the CAV actually left the control zone)."""
        self.pending = {}
        s = dict(self.stats)
        # Safety interventions only: a barrier slowed the CAV below a_raw. Speed-limit clips and
        # raises (a stopped CAV asked to brake) are counted apart (cbf_speed_clips, cbf_raise_rate).
        s["cbf_intervention_rate"] = s["cbf_interventions"] / max(s["lower_steps"], 1)
        s["cbf_raise_rate"] = s["cbf_raised"] / max(s["lower_steps"], 1)
        s["mean_goal_shortfall"] = s["goal_shortfall_sum"] / max(s["goal_count"], 1)
        s["collisions"] = env.stats["collisions"]
        s["teleports"] = env.stats["teleports"]
        s["leader_junction_foes"] = env.stats["leader_junction_foes"]
        s["leader_bad_gaps"] = env.stats["leader_bad_gaps"]
        s.update(self._episode_rates(s))
        s["weight_veh"], s["weight_ped"], s["weight_bike"] = self.weights   # per episode if preference_conditioned
        # SAC diagnostics: episode means over the updates; alpha as it stands after the last one.
        for k, total in self._loss_sum.items():
            s[k] = self.losses[k] if k.endswith("_alpha") else total / self._loss_n[k]
        s["lower_updates"] = self._loss_n.get("lower_q_loss", 0)
        s["upper_updates"] = self._loss_n.get("upper_q_loss", 0)
        s["violation_log"] = self.violation_log
        return s

    @staticmethod
    def _episode_rates(s):
        """Rates and means of the episode sums in s (nan where nothing was counted)."""
        def ratio(num, den):
            return num / den if den else float("nan")

        steps = s["lower_steps"]
        policy_steps = steps - s["lower_random_steps"]
        a_mean = ratio(s["a_raw_sum"], policy_steps)
        parts = [s[f"r_lower_{t}_sum"] for t in ("energy", "distance", "intervention", "headway", "goal", "standstill",
                                                 "closing")]
        out = {
            # CBF reliance: how often (any size, and above 0.1 / 0.5 m/s^2) and how much
            "cbf_corr_per_step": ratio(s["cbf_corr_sum"], steps),
            "cbf_corr_per_intervention": ratio(s["cbf_corr_sum"], s["cbf_interventions"]),
            "cbf_rate_gt01": ratio(s["cbf_interventions_gt01"], steps),
            "cbf_rate_gt05": ratio(s["cbf_interventions_gt05"], steps),
            "h_green_neg_rate": ratio(s["h_green_neg_steps"], s["lead_steps"]),
            "h_green_neg_depth_mean": ratio(s["h_green_neg_depth_sum"], s["h_green_neg_steps"]),
            "red_cannot_stop_rate": ratio(s["red_cannot_stop_steps"], s["red_active_steps"]),
            "hard_brake_rate": ratio(s["hard_brake_steps"], steps),
            "jerk_abs_mean": ratio(s["jerk_abs_sum"], s["jerk_count"]),
            "a_raw_mean": a_mean,
            "a_raw_std": float(np.sqrt(max(0.0, ratio(s["a_raw_sq_sum"], policy_steps) - a_mean ** 2)))
            if policy_steps else float("nan"),
            "a_raw_saturation": ratio(s["a_raw_saturated"], policy_steps),
            "r_lower_per_step": ratio(s["r_lower_sum"], steps),
            "r_lower_intervention_share": ratio(abs(s["r_lower_intervention_sum"]), sum(abs(x) for x in parts)),
            "goal_reached_share": ratio(s["goal_reached"], s["goal_count"]),
            "mean_goal_overshoot": ratio(s["goal_overshoot_sum"], s["goal_count"]),
            # standing without right-of-way: share of those steps with room to spare, and the mean room
            "stand_gap_share": ratio(s["stand_gap_steps"], s["stand_red_steps"]),
            # share of controlled steps whose acceleration the CBF / SUMO finally set (last_word_*)
            "last_word_cbf_rate": ratio(s["last_word_cbf"], s["last_word_steps"]),
            "last_word_sumo_rate": ratio(s["last_word_sumo"], s["last_word_steps"]),
            "mean_stand_excess": ratio(s["stand_excess_sum"], s["stand_red_steps"]),
            "upper_decision_ms_mean": ratio(s["upper_decision_ms_sum"], s["upper_decision_count"]),
            "lower_act_ms_mean": ratio(s["lower_act_ms_sum"], s["lower_act_count"]),
            "wm_online_queue_bias": ratio(s["wm_queue_err_sum"], s["wm_queue_n"]),
            "wm_online_queue_mae": ratio(s["wm_queue_abs_err_sum"], s["wm_queue_n"]),
        }
        for b in BOUND_NAMES[:B_SPEED]:
            out[f"cbf_corr_per_intervention_{b}"] = ratio(s[f"cbf_corr_{b}_sum"], s[f"cbf_interventions_{b}"])
        for g in ("hdv", "bike", "bike_shared", "bike_lane"):
            n = s[f"wm_pos_n_{g}"]
            out[f"wm_online_{g}_pos_bias"] = ratio(s[f"wm_pos_err_{g}_sum"], n)
            out[f"wm_online_{g}_pos_rmse"] = float(np.sqrt(s[f"wm_pos_err2_{g}_sum"] / n)) if n else float("nan")
        for w in (2, 3):
            out[f"phase_pred{w}_acc"] = ratio(s[f"phase_pred{w}_hit"], s[f"phase_pred{w}_n"])
            out[f"phase_hold{w}_acc"] = ratio(s[f"phase_hold{w}_hit"], s[f"phase_pred{w}_n"])
        out["ped_pred_mae"] = ratio(s["ped_pred_abs_err_sum"], s["ped_pred_n"])
        out["ped_pred_bias"] = ratio(s["ped_pred_err_sum"], s["ped_pred_n"])
        out["ped_pred_actual_mean"] = ratio(s["ped_pred_actual_sum"], s["ped_pred_n"])
        return out

    def _score_phase_prediction(self, k, ped_counts):
        """Score the phase predictions of the last two decisions against phase k chosen now: the
        one made a decision ago predicted this window (2), the one before it this window as its
        window 3; holding the phase then in force is the naive alternative. Also each served
        crossing's predicted waiting pedestrians (from a decision ago) against ped_counts now."""
        s, hist = self.stats, self._pred_hist
        if len(hist) >= 1 and hist[-1] is not None:
            p = hist[-1]
            s["phase_pred2_n"] += 1
            s["phase_pred2_hit"] += int(p["k"][0] == k)
            s["phase_hold2_hit"] += int(p["k_now"] == k)
            for c in self.plan.served_crossings:
                if c in p["peds"]:
                    e = float(p["peds"][c]) - float(ped_counts.get(c, 0))
                    s["ped_pred_n"] += 1
                    s["ped_pred_err_sum"] += e
                    s["ped_pred_abs_err_sum"] += abs(e)
                    s["ped_pred_actual_sum"] += float(ped_counts.get(c, 0))
        if len(hist) >= 2 and hist[-2] is not None and len(hist[-2]["k"]) > 1:
            p = hist[-2]
            s["phase_pred3_n"] += 1
            s["phase_pred3_hit"] += int(p["k"][1] == k)
            s["phase_hold3_hit"] += int(p["k_now"] == k)
