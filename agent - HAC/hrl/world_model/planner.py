"""World model used between the levels at each upper decision (Sec. 4.1, 4.3, 4.5, 7.3).

Builds the lane batch from SUMO observations, the per-road-user signal timeline of the
selected and predicted phases, pedestrian yield points and predicted green starts; rolls
the lanes out; and returns each CAV's window-end target s_ref. Also predicts phases for
windows 2..H_w and runs the optional upper lookahead.

WorldModelPlanner is mixed into HACController (hac_loop.py) and uses its attributes:
cfg, plan, wm, upper, tracker, weights, training, episode, n_window and _upper_state
(from UpperDecisionMixin).
"""
import copy

import numpy as np
import torch

from ..upper.signal_plan import GREEN
from ..upper.masking import gap_out_state
from ..upper.reward import upper_reward, upper_reward_parts
from ..upper.state import phase_demand
from .rollout import BIG, TYPE_BIKE, TYPE_CAV, TYPE_HDV, LaneState
from .yields import yield_points


class WorldModelPlanner:
    @property
    def phase_prediction(self):
        if getattr(self, "signal_source", None) is not None:
            return "hold"        # another controller's signal (README Departures 31): only its committed plan is known
        if self.cfg.phase_prediction == "policy" and (not self.training or bool(self.cfg.init_from) or
                                                      self.episode >= self.cfg.phase_prediction_warmup_episodes):
            return "policy"
        return "hold"

    def _lane_batch(self, obs):
        """One row per road lane: the car lanes (plan.lane_ids), then the bike lanes."""
        rows = []
        for j in range(len(self.plan.road_lane_ids)):
            sel = np.where(obs["lane"] == j)[0] if len(obs["ids"]) else np.zeros(0, int)
            before = sel[obs["x"][sel] < 0]
            crossed = sel[obs["x"][sel] >= 0]
            order = list(before[np.argsort(-obs["x"][before])])
            if crossed.size:
                order = [int(crossed[np.argmin(obs["x"][crossed])])] + order
            rows.append(order)
        B, N = len(rows), max(1, max(len(r) for r in rows))
        x = np.full((B, N), -BIG, np.float32)
        v, L, delay = np.zeros((B, N), np.float32), np.zeros((B, N), np.float32), np.zeros((B, N), np.float32)
        vt = np.full((B, N), TYPE_HDV, np.int64)
        valid = np.zeros((B, N), bool)
        links = np.full((B, N), -1, np.int64)
        where = {}
        cav_past_line = self.cfg.cav_release == "exit"   # else a crossed CAV is SUMO-driven: an HDV here
        for b, order in enumerate(rows):
            for n, i in enumerate(order):
                x[b, n], v[b, n], L[b, n], delay[b, n] = obs["x"][i], obs["v"][i], obs["L"][i], obs["delay"][i]
                rl_cav = obs["is_cav"][i] and (obs["x"][i] < 0 or cav_past_line)
                vt[b, n] = TYPE_CAV if rl_cav else (TYPE_BIKE if obs["is_bike"][i] else TYPE_HDV)
                valid[b, n] = True
                links[b, n] = obs["link"][i] if obs["x"][i] < 0 else -1
                where[obs["ids"][i]] = (b, n)
        t = torch.from_numpy
        bike_lane = torch.from_numpy(np.arange(B)[:, None] >= len(self.plan.lane_ids))   # rows after the car lanes
        return LaneState(t(x), t(v), t(L), t(vt), t(valid), t(delay), bike_lane=bike_lane), links, where

    def _codes(self, timeline, links):
        """Signal code of every road user at every step of a state-index timeline -> [T, B, N]."""
        table = np.stack([self.plan.state_codes[self.plan.all_states[i]] for i in timeline])   # [T, n_links]
        safe = np.where(links >= 0, links, 0)
        codes = table[:, safe]
        codes[:, links < 0] = GREEN
        return torch.from_numpy(codes)

    def _yield(self, timeline, links, ped_counts):
        """Pedestrian yield points along a state-index timeline (world_model/yields.py, the rule
        residual training uses too)."""
        ya, yx = yield_points(self.plan, links, [self.plan.all_states[i] for i in timeline], ped_counts)
        return torch.from_numpy(ya), torch.from_numpy(yx)

    def _green_start(self, codes, st):
        T = codes.shape[0]
        green = codes == GREEN
        first = torch.where(green.any(0), green.float().argmax(0).float(), torch.full(st.x.shape, float(T)))
        gs = first * self.cfg.dt
        none = ~green.any(0)
        return torch.where(none, torch.full_like(gs, T * self.cfg.dt + self.cfg.window), gs)

    @staticmethod
    def _row_stats(st):
        """Per row, as SUMOEnv.lane_stats: halting road users before the line, all road users
        before the line, their mean delay, their mean speed (nan for an empty row)."""
        before = st.valid & (st.x < 0)
        n = before.sum(1).float()
        q = (before & (st.v < 0.1)).sum(1).float()
        d = torch.where(before, st.delay, torch.zeros_like(st.delay)).sum(1) / n.clamp(min=1)
        v = torch.where(before.any(1), torch.where(before, st.v, torch.zeros_like(st.v)).sum(1) / n.clamp(min=1),
                        torch.full((st.x.shape[0],), float("nan")))
        return q, n, d, v

    def _predicted_upper(self, st, tracker, ped_counts, ped_delays, lane_wait=None, ped_wait=None, links=None):
        J = len(self.plan.lane_ids)
        q, n, d, v = self._row_stats(st)
        v = torch.nan_to_num(v[:J], nan=self.cfg.v_max)
        pdem = None
        if self.cfg.upper_state_phase_demand and links is not None:     # README Departures 24
            before = (st.valid & (st.x < 0)).numpy()
            lk = np.asarray(links)
            pdem = phase_demand(self.cfg, self.plan, link=lk[before], v=st.v.numpy()[before],
                                bike=(st.vtype == TYPE_BIKE).numpy()[before], ped_counts=ped_counts,
                                lane_wait=lane_wait, ped_wait=ped_wait)
        return self._upper_state(tracker, q[:J].numpy(), n[:J].numpy(), d[:J].numpy(), v.numpy(), ped_counts,
                                 ped_delays, q[J:].numpy(), n[J:].numpy(), d[J:].numpy(), lane_wait=lane_wait,
                                 ped_wait=ped_wait, phase_dem=pdem)

    def _set_gap_block(self, tracker, st, links, ped_counts):
        """Gap-out (cfg.gap_out, README Departures 26) of a predicted tracker from a rolled-out state:
        no one served by its phase and someone waiting at red at that moment (the controller also asks
        for gap_out s of empty green; the prediction has only the option-end state)."""
        tracker.gap_block = False
        if self.cfg.gap_out > 0 and links is not None:
            before = (st.valid & (st.x < 0)).numpy()
            lk = np.asarray(links)
            served, waiting = gap_out_state(self.cfg, self.plan, tracker.k, link=lk[before],
                                            dist=-st.x.numpy()[before], v=st.v.numpy()[before], ped_counts=ped_counts)
            tracker.gap_block = (not served) and waiting

    def _advance_ped_wait(self, ped_wait, k, schedule, arrivals=None):
        """Each crossing's longest pedestrian wait at the end of an option (as _advance_prediction
        moves the counts and mean waits): 0 for a crossing green in phase k, the option's length
        longer for one where someone waits; with arrivals (_ped_arrivals) a crossing nobody waited
        at gets half the option's length (its arrivals' mean wait)."""
        d = len(schedule) * self.cfg.dt
        out = {}
        for c, w in (ped_wait or {}).items():
            if self.plan.crossing_green(k, c):
                out[c] = 0.0
            elif w > 0:
                out[c] = w + d
            else:
                out[c] = 0.5 * d if arrivals and arrivals.get(c, 0.0) > 0 else 0.0
        return out

    def _ped_arrivals(self, t0, t1):
        """Pedestrians expected to reach each crossing between t0 and t1 s from now, from the
        repo's constant-speed forecast (SUMOEnv.pedestrian_forecast, cfg.wm_ped_forecast): each
        forecast step counts in proportion to its overlap with [t0, t1]. None without a forecast."""
        fc = getattr(self, "_ped_forecast", None)
        if not fc or t1 <= t0:
            return None
        slot = fc["slot"]
        out = {}
        for c, arr in fc["arrivals"].items():
            lo = np.arange(len(arr)) * slot
            overlap = np.clip(np.minimum(lo + slot, t1) - np.maximum(lo, t0), 0.0, slot) / slot
            out[c] = float((np.asarray(arr, float) * overlap).sum())
        return out

    def _predicted_ped_wait_charge(self, ped_wait, schedule):
        """The pedestrian starvation charge (upper/reward.py ped_wait_cost_rate) integrated over an
        option: each served crossing's longest wait grows until its walk starts (_ped_wait_seconds)."""
        cfg = self.cfg
        if cfg.ped_wait_slope <= 0:
            return 0.0
        total = 0.0
        for c in self.plan.served_crossings:
            w0 = (ped_wait or {}).get(c, 0.0)
            if w0 <= 0:
                continue
            t = np.arange(1, int(round(self._ped_wait_seconds(schedule, c) / cfg.dt)) + 1) * cfg.dt
            charge = np.minimum(cfg.ped_wait_slope * np.maximum(0.0, w0 + t - cfg.ped_wait_grace), cfg.ped_wait_cap)
            total += float(charge.sum() * cfg.dt)
        return total

    def _lane_green_steps(self, schedule):
        """(len(schedule), J) bool: car lane j has a green (G or g) link in the schedule's state at step p."""
        links = [self.plan.lane_links[lane] for lane in self.plan.lane_ids]
        return np.array([[any(self.plan.all_states[idx][l] in "Gg" for l in ls) for ls in links] for idx in schedule],
                        bool).reshape(len(schedule), len(links))

    def _lane_wait_path(self, lane_wait, schedule):
        """Each car lane's longest wait at every step of an option (as for the waiting pedestrians):
        it grows while the lane is red and someone waits on it, and is 0 from the lane's first green
        step on (its waiting road users start to move). Arrivals are not predicted."""
        J = len(self.plan.lane_ids)
        w0 = np.zeros(J) if lane_wait is None else np.asarray(lane_wait, float)
        green = self._lane_green_steps(schedule)
        served = np.logical_or.accumulate(green, axis=0) if len(schedule) else np.zeros((0, J), bool)
        t = (np.arange(len(schedule)) + 1)[:, None] * self.cfg.dt
        return np.where(served | (w0 <= 0)[None, :], 0.0, w0[None, :] + t)

    def _advance_lane_wait(self, lane_wait, k, schedule):
        """Each car lane's longest wait at the end of an option (_lane_wait_path's last step)."""
        path = self._lane_wait_path(lane_wait, schedule)
        if len(path):
            return path[-1]
        return np.zeros(len(self.plan.lane_ids)) if lane_wait is None else np.asarray(lane_wait, float)

    def _predicted_wait_charge(self, lane_wait, schedule):
        """The starvation charge (upper/reward.py wait_cost_rate) integrated over an option, from the
        predicted lane waits (_lane_wait_path), in the units of r_upper's veh term."""
        cfg = self.cfg
        path = self._lane_wait_path(lane_wait, schedule)
        charge = np.minimum(cfg.wait_slope * np.maximum(0.0, path - cfg.wait_grace), cfg.wait_cap)
        return float(charge.sum() * cfg.dt)

    def _ped_wait_seconds(self, schedule, crossing):
        """Seconds of a schedule before crossing gets its walk (all of it if it never does): how
        long the pedestrians now waiting for it wait during the option. Arrivals are not predicted."""
        link = self.plan.crossing_link.get(crossing)
        if link is not None:
            for p, idx in enumerate(schedule):
                if self.plan.all_states[idx][link] in "Gg":
                    return p * self.cfg.dt
        return len(schedule) * self.cfg.dt

    def _advance_prediction(self, tracker, ped_counts, ped_delays, k, schedule, n_clear, arrivals=None):
        """Tracker, pedestrian counts N_m and mean waits D_m at the end of the option: a crossing
        green in phase k is cleared; elsewhere the same pedestrians wait the option's length longer.
        arrivals (_ped_arrivals, cfg.wm_ped_forecast): pedestrians expected to reach each crossing
        during the option join its count there (they walk on if phase k serves it), waiting half
        the option on average."""
        tr = copy.copy(tracker)
        tr.gap_block = False                     # set from the predicted state (_set_gap_block)
        tr.begin_green(k, ped_counts)
        for p in range(len(schedule)):
            tr.advance(self.cfg.dt, p >= n_clear)
        d = len(schedule) * self.cfg.dt
        cleared = {c: self.plan.crossing_green(k, c) for c in ped_counts}
        counts = {c: (0 if cleared[c] else n) for c, n in ped_counts.items()}
        delays = {c: (ped_delays.get(c, 0.0) + d if counts[c] else 0.0) for c in ped_counts}
        if arrivals:
            for c, a in arrivals.items():
                if c in counts and a > 0 and not cleared[c]:
                    n0 = counts[c]
                    counts[c] = n0 + a
                    delays[c] = (n0 * delays[c] + a * 0.5 * d) / (n0 + a)
        return tr, counts, delays

    @torch.no_grad()
    def _plan_sequence(self, st, links, ped_counts, ped_delays, k1, sched1, n_clear1):
        """Phases for windows 1..H_w: k1, then hold or the upper SAC applied to the rolled-out state."""
        seq = [(k1, sched1, n_clear1)]
        if self.cfg.H_w <= 1:
            return seq
        t1 = len(sched1) * self.cfg.dt          # end of the current option, s from now
        arr = self._ped_arrivals(0.0, t1)        # README Departures 19 (None without the forecast)
        tracker, peds, delays = self._advance_prediction(self.tracker, ped_counts, ped_delays, k1, sched1, n_clear1,
                                                         arr)
        lw = self._advance_lane_wait(getattr(self, "_lane_wait", None), k1, sched1)
        pw = self._advance_ped_wait(getattr(self, "_ped_wait", None), k1, sched1, arr)
        # what is scored at the next decisions (hac_loop._score_phase_prediction)
        self._seq_pred = {"k_now": int(k1), "k": [], "peds": dict(peds)}
        state, prev = st, k1
        for _ in range(2, self.cfg.H_w + 1):
            if self.phase_prediction == "hold":
                k = prev
            else:
                timeline = seq[-1][1]
                codes = self._codes(timeline, links)
                ya, yx = self._yield(timeline, links, peds)
                _, _, state = self.wm.rollout(state, codes, ya, yx, self._green_start(codes, state), use_glosa=False)
                self._set_gap_block(tracker, state, links, peds)
                k = self.upper.act(self._predicted_upper(state, tracker, peds, delays, lw, pw, links), tracker.mask(),
                                   deterministic=True)
            sched, n_clear = self.plan.option_schedule(prev, k, self.n_window)
            seq.append((k, sched, n_clear))
            self._seq_pred["k"].append(int(k))
            t0, t1 = t1, t1 + len(sched) * self.cfg.dt
            arr = self._ped_arrivals(t0, t1)
            tracker, peds, delays = self._advance_prediction(tracker, peds, delays, k, sched, n_clear, arr)
            lw = self._advance_lane_wait(lw, k, sched)
            pw = self._advance_ped_wait(pw, k, sched, arr)
            prev = k
        return seq

    @torch.no_grad()
    def compute_targets(self, obs, ped_counts, ped_delays, k1, sched1, n_clear1, zone):
        """For every zone CAV before the stop line: s_ref, its predicted position at option end,
        and red_cap, the meters the reference drives in the option without right-of-way (in
        red_regime: red, or a yellow it could stop for when it started; lower/reward.py
        red_distance_credit).

        Also sets self.wm_pred (None when there is no rollout) for the training log: every HDV's
        and cyclist's predicted x at the option's end and each car lane's predicted halting
        count then, scored against SUMO when the option ends (hac_loop._score_wm_prediction)."""
        targets, red_caps = {}, {}
        self.wm_pred = None
        cav_before = [i for i in zone if obs["x"][i] < 0]
        if not cav_before:
            return targets, red_caps
        st, links, where = self._lane_batch(obs)
        seq = self._plan_sequence(st, links, ped_counts, ped_delays, k1, sched1, n_clear1)
        timeline = [idx for _, sched, _ in seq for idx in sched]
        codes = self._codes(timeline, links)
        ya, yx = self._yield(timeline, links, ped_counts)
        green_start = self._green_start(codes, st)
        xs, vs, _ = self.wm.rollout(st, codes, ya, yx, green_start, use_glosa=True)
        T1 = len(sched1)
        red_moved = self.wm.red_distance(st, xs, vs, codes, T1)              # [B, N]
        horizon = len(timeline) * self.cfg.dt         # beyond the plan: no green predicted
        self._green_at = {obs["ids"][i]: float(green_start[where[obs["ids"][i]]]) for i in cav_before
                          if float(green_start[where[obs["ids"][i]]]) < horizon}
        for i in cav_before:
            b, n = where[obs["ids"][i]]
            s_ref = float(obs["odo"][i] + (xs[T1, b, n] - st.x[b, n]))
            cap = float(red_moved[b, n])
            # A non-finite target would make the CAV's S_lower, and so its action, NaN (and the
            # command a stop). Such a CAV gets no target this option (u_goal = 0), as one the
            # world model does not cover. self.stats is the controller's (counted in the log).
            if not (np.isfinite(s_ref) and np.isfinite(cap)):
                self.stats["wm_nonfinite_targets"] = self.stats.get("wm_nonfinite_targets", 0) + 1
                continue
            targets[obs["ids"][i]] = s_ref
            red_caps[obs["ids"][i]] = cap
        x_end, v_end = xs[T1], vs[T1]
        halting = (st.valid & (x_end < 0) & (v_end < 0.1)).sum(1)[:len(self.plan.lane_ids)]
        J = len(self.plan.lane_ids)
        self.wm_pred = {"x": {vid: (float(x_end[b, n]), int(st.vtype[b, n]), b >= J) for vid, (b, n) in where.items()
                              if int(st.vtype[b, n]) != TYPE_CAV},
                        "halting": halting.numpy().astype(float)}
        return targets, red_caps

    @torch.no_grad()
    def _lookahead(self, obs, ped_counts, ped_delays, mask):
        """Sec. 4.5: score each legal phase by predicted r_upper + discounted upper value."""
        st, links, _ = self._lane_batch(obs)
        best, best_score = None, -np.inf
        for k in np.flatnonzero(mask):
            sched, n_clear = self.plan.option_schedule(self.tracker.k, int(k), self.n_window)
            codes = self._codes(sched, links)
            ya, yx = self._yield(sched, links, ped_counts)
            xs, vs, end = self.wm.rollout(st, codes, ya, yx, self._green_start(codes, st), use_glosa=True)
            arr = self._ped_arrivals(0.0, len(sched) * self.cfg.dt)
            tr, peds, delays = self._advance_prediction(self.tracker, ped_counts, ped_delays, int(k), sched, n_clear,
                                                        arr)
            lw = self._advance_lane_wait(getattr(self, "_lane_wait", None), int(k), sched)
            pw = self._advance_ped_wait(getattr(self, "_ped_wait", None), int(k), sched, arr)
            s_next = self._predicted_upper(end, tr, peds, delays, lw, pw, links)
            d = len(sched) * self.cfg.dt
            J = len(self.plan.lane_ids)
            if self.cfg.upper_delay_charge == "new":     # delay gained during the option
                gained = self.wm.new_delay(st, xs, vs, len(sched))
                veh, bike = float(gained[:J].sum()), float(gained[J:].sum())
                ped = sum(n_c * self._ped_wait_seconds(sched, c) for c, n_c in ped_counts.items())
            else:                                        # built-up delay at option end x duration
                _, n, dl, _ = self._row_stats(end)
                veh = float((n[:J] * dl[:J]).sum()) * d
                bike = float((n[J:] * dl[J:]).sum()) * d
                ped = sum(peds[c] * delays[c] for c in peds) * d
            switch = self.cfg.switch_cost * (n_clear > 0)
            # the starvation charge of the option, as r_upper charges it (README Departures 10)
            wait = self._predicted_wait_charge(getattr(self, "_lane_wait", None), sched)
            prio = 0.0
            if self.cfg.wait_priority > 0:     # README Departures 27: built-up delay, option start and end averaged
                _, n0, d0, _ = self._row_stats(st)
                _, n1, d1, _ = self._row_stats(end)
                prio = 0.5 * (float((n0[:J] * d0[:J]).sum()) + float((n1[:J] * d1[:J]).sum())) / self.cfg.wait_priority * d
            ped_wait = self._predicted_ped_wait_charge(getattr(self, "_ped_wait", None), sched)   # Departures 17
            c_parts, r_fixed = upper_reward_parts(self.cfg, veh=veh, ped=ped, bike=bike, starv=wait, prio=prio,
                                                  ped_wait=ped_wait, switch=switch, corr2=0.0)
            r = upper_reward(self.cfg, self.weights, c_parts, r_fixed)
            self._set_gap_block(tr, end, links, peds)
            score = r + self.cfg.gamma_up ** (d / self.cfg.window) * float(self.upper.value(s_next, tr.mask())[0])
            if score > best_score:
                best, best_score = int(k), score
        return best
