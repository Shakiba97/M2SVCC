"""Upper-level decisions inside the HAC loop: S_upper, phase selection, and the upper
transition (reward, B_upper storage, updates) at the end of each option.

UpperDecisionMixin is mixed into HACController (hac_loop.py) and uses its attributes:
cfg, plan, upper, tracker, option, weights, training, episode, stats, _record_losses, decisions,
_last_cost, _lookahead (from WorldModelPlanner), and for the MPC warm start teacher,
_network_state, _choice and demo_rows.
"""

import sys

import numpy as np

from .reward import upper_reward, upper_reward_parts
from .state import upper_obs


class UpperDecisionMixin:
    def _upper_state(self, tracker, q, n, d, v, ped_counts, ped_delays, bike_q, bike_n, bike_d, lane_wait=None,
                     ped_wait=None, phase_dem=None):
        return upper_obs(self.cfg, self.plan, phase_k=tracker.k, g_elapsed=tracker.g_elapsed, q=q, n=n, d=d, v=v,
                         ped_counts=ped_counts, ped_delays=ped_delays,
                         t_ped_elapsed=tracker.ped_elapsed if tracker.ped_active else 0.0,
                         bike_q=bike_q, bike_n=bike_n, bike_d=bike_d, weights=self.weights, lane_wait=lane_wait,
                         ped_wait=ped_wait, phase_dem=phase_dem)

    def _select_phase(self, s_up, mask, obs, ped_counts, ped_delays):
        """Phase k of the next option. Sets self._choice = (teacher_k, source) for the transition."""
        legal = np.flatnonzero(mask)
        if len(legal) == 1:
            self.stats["masked_decisions"] += 1
            self._choice = (-1, "forced")
            return int(legal[0])
        if self.teacher is not None:        # recording MPC demonstrations (record_mpc_upper.py)
            k, teacher_k, source = self.teacher.choose(self._network_state, self.tracker.k, mask)
            self._choice = (teacher_k, source)
            return k
        if (self.training and not (self.cfg.upper_init or self.cfg.init_from)
                and self.episode < self.cfg.upper_random_episodes):
            self._choice = (-1, "random")
            return int(np.random.choice(legal))
        self._choice = (-1, "policy")
        if self.cfg.upper_lookahead:
            # NumPy, not Python's random: the repo's route generator reseeds Python's random with
            # the traffic seed every episode; NumPy's generator follows agent_seed only.
            if self.training and np.random.random() < self.cfg.lookahead_epsilon:
                return int(np.random.choice(legal))
            return self._lookahead(obs, ped_counts, ped_delays, mask)
        return self.upper.act(s_up, mask, deterministic=not self.training)

    def _finish_option(self, s_next, mask_next, done):
        opt = self.option
        if opt is None:
            return
        d = opt.duration(self.cfg.dt)
        if self.cfg.upper_reward_mode == "end_of_window":
            veh, ped, bike = self._last_cost[0] * d, self._last_cost[1] * d, self._last_cost[2] * d
            wait, ped_wait, prio = self._last_wait * d, self._last_ped_wait * d, self._last_prio * d
        else:
            veh, ped, bike = opt.veh_int, opt.ped_int, opt.bike_int
            wait, ped_wait, prio = opt.wait_int, opt.ped_wait_int, opt.prio_int
        switch = self.cfg.switch_cost * (opt.n_clear > 0)                 # f_transit-like, per phase change
        # r = -scale (alpha c_veh + beta c_ped + gamma c_bike) + r_fixed (upper/reward.py upper_reward_parts):
        # the waiting-time priority sits in the vehicle share, as f_delay sits inside Wv [...] in the MPC;
        # the starvation charges in the alpha / beta shares, or at a fixed weight (cfg.upper_charges_outside)
        c_parts, r_fixed = upper_reward_parts(self.cfg, veh=veh, ped=ped, bike=bike, starv=wait, prio=prio,
                                              ped_wait=ped_wait, switch=switch, corr2=opt.corr2)
        r = upper_reward(self.cfg, self.weights, c_parts, r_fixed)
        # One non-finite row in B_upper turns the SAC's weights into NaN at its next update, for
        # good (a 1 Dec pilot crashed so at episode 10 on a NaN r_upper with finite states). Such
        # a row is dropped and counted, as B_lower's are, and its terms are printed once.
        if not (np.isfinite(r) and np.isfinite(c_parts).all() and np.isfinite(opt.s_upper).all()
                and np.isfinite(s_next).all()):
            self.stats["upper_nonfinite_rows"] += 1
            if self.stats["upper_nonfinite_rows"] == 1:
                print(f"WARNING: non-finite upper transition dropped (episode {self.episode}): r {r}, veh {veh}, "
                      f"ped {ped}, bike {bike}, wait {wait}, ped_wait {ped_wait}, corr2 {opt.corr2}, duration {d}, s finite "
                      f"{bool(np.isfinite(opt.s_upper).all())}, s2 finite {bool(np.isfinite(s_next).all())}",
                      file=sys.stderr)
            return
        self.stats["r_upper_sum"] += r
        self.stats["upper_decisions"] += 1
        # r_upper by term: the unweighted cost integrals (units follow upper_delay_charge) and the
        # two penalties as subtracted from r (logging only).
        self.stats["upper_cost_veh"] += veh
        self.stats["upper_cost_ped"] += ped
        self.stats["upper_cost_bike"] += bike
        self.stats["upper_cost_wait"] += wait + prio      # starvation charge + waiting-time priority, as before
        self.stats["upper_cost_ped_wait"] += ped_wait
        self.stats["upper_switch_penalty"] += self.cfg.upper_reward_scale * switch
        self.stats["upper_cbf_penalty"] += self.cfg.lambda_cbf * opt.corr2
        if self.demo_rows is not None:
            self.demo_rows.append({"s": np.asarray(opt.s_upper, np.float32), "a": int(opt.k), "r": float(r),
                                   "s2": np.asarray(s_next, np.float32), "done": float(done), "duration": float(d),
                                   "mask": np.asarray(opt.mask, np.float32),
                                   "mask2": np.asarray(mask_next, np.float32),
                                   "teacher_k": int(opt.teacher_k), "source": opt.source})
        # cfg.upper_freeze_after (README Departures 21): late in training only the lower level learns
        frozen_upper = 0 < self.cfg.upper_freeze_after <= self.episode
        if self.training and not frozen_upper:
            extra = {"c": [c_parts], "r_fixed": [r_fixed]} if getattr(self.upper, "relabel", False) else {}
            self.upper.buffer.add_batch(s=[opt.s_upper], a=[opt.k], r=[r], s2=[s_next], done=[float(done)],
                                        duration=[d], mask=[opt.mask], mask2=[mask_next], **extra)
            self.decisions += 1
            if (self.decisions % self.cfg.upper_update_every == 0
                    and self.upper.buffer.size >= max(self.cfg.batch_upper, self.cfg.upper_warmup_transitions)):
                # After an MPC warm start the actor stays as pre-trained while the critic
                # adapts to the agent's own transitions.
                frozen = bool(self.cfg.upper_init) and self.episode < self.cfg.upper_actor_freeze_episodes
                for _ in range(self.cfg.upper_updates_per):
                    self._record_losses(self.upper.update(self.cfg.batch_upper, update_actor=not frozen))
