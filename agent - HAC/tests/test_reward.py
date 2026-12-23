"""Stand-alone checks of the window-end credit for meters driven without right-of-way
(hrl/lower/reward.py red_distance_credit, its cap from hrl/world_model/rollout.py red_distance)
and of the delay the upper reward charges (time loss in the world model, n_j d_j per lane, and
with upper_delay_charge = "new" only the delay gained each step).
No SUMO. Run: python tests/test_reward.py"""
import os
import sys
from types import SimpleNamespace

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hac_config import HACConfig  # noqa: E402
from hrl.env.sumo_env import HRLIntersection  # noqa: E402
from hrl.lower.reward import (closing_metres, lower_step_reward, packed_room, red_distance_credit,  # noqa: E402
                              standstill_excess)
from hrl.upper.reward import upper_cost_terms, wait_cost_rate  # noqa: E402
from hrl.upper.signal_plan import GREEN, RED  # noqa: E402
from hrl.upper.decision import UpperDecisionMixin  # noqa: E402
from hrl.upper.option import Option  # noqa: E402
from hrl.world_model.planner import WorldModelPlanner  # noqa: E402
from hrl.world_model.rollout import BIG, TYPE_CAV, TYPE_HDV, LaneState, LaneWorldModel  # noqa: E402
from test_bike_setup import plan_for  # noqa: E402


def one_cav(x, v):
    t = lambda a, d=torch.float32: torch.tensor([[a]], dtype=d)  # noqa: E731
    return LaneState(t(x), t(v), torch.full((1, 1), 5.0), t(TYPE_CAV, torch.long),
                     torch.ones((1, 1), dtype=torch.bool), torch.zeros((1, 1)))


def roll(st, codes, green_start):
    wm = LaneWorldModel(HACConfig())
    codes = torch.tensor(codes).view(-1, 1, 1)
    ya = torch.zeros(codes.shape, dtype=torch.bool)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, ya, torch.full((1, 1), BIG), torch.full((1, 1), green_start))
        cap = wm.red_distance(st, xs, vs, codes, codes.shape[0])[0, 0].item()
    return xs[:, 0, 0], cap


def test_credit_is_capped():
    got = red_distance_credit(np.array([10.0, 40.0, 5.0]), np.array([30.0, 30.0, -1.0]))
    assert np.allclose(got, [10.0, 30.0, 0.0])          # behind: own meters; ahead: the cap; never < 0


def test_cap_is_the_red_part_only():
    # Red for 4 s, then green for 6 s: only the reference's meters before green count.
    xs, cap = roll(one_cav(-60.0, 10.0), [RED] * 8 + [GREEN] * 12, green_start=4.0)
    assert xs[8] < 0                                       # still before the line when green starts
    assert abs(cap - (xs[8] - xs[0]).item()) < 1e-4, (cap, xs[8] - xs[0])
    assert 0 < cap < (xs[-1] - xs[0]).item()
    print(f"red part {cap:.1f} m of {(xs[-1] - xs[0]).item():.1f} m in the option")


def test_all_red_cap_stops_at_line():
    # Red for the whole option, green not before 15 s: GLOSA creeps, never past the line.
    xs, cap = roll(one_cav(-30.0, 13.0), [RED] * 20, green_start=15.0)
    assert abs(cap - (xs[-1] - xs[0]).item()) < 1e-4
    assert 0 < cap <= 30.0 and xs.max().item() <= 0.0
    print(f"all red: the reference moves {cap:.1f} m of the 30 m to the line")


def test_creeping_cav_has_time_loss_but_no_wait():
    # The README example: a CAV 100 m out at 13 m/s, red for 15 s. GLOSA creeps instead of stopping.
    codes = torch.tensor([RED] * 30).view(-1, 1, 1)
    out = {}
    for mode in ("time_loss", "waiting"):
        cfg = HACConfig(upper_delay=mode)
        with torch.no_grad():
            xs, vs, end = LaneWorldModel(cfg).rollout(one_cav(-100.0, 13.0), codes, torch.zeros(codes.shape, dtype=torch.bool),
                                                      torch.full((1, 1), BIG), torch.full((1, 1), 15.0))
        out[mode] = end.delay[0, 0].item()
    sumo = (cfg.dt * (1 - vs[1:, 0, 0] / cfg.v_max)).sum().item()    # SUMO's per-step sum
    assert abs(out["time_loss"] - sumo) < 1e-4 and vs[1:, 0, 0].min() > 0.1
    late = 15.0 - (xs[-1, 0, 0] - xs[0, 0, 0]).item() / cfg.v_max     # time taken - time at 13 m/s
    assert abs(out["time_loss"] - late) < 0.2, (out["time_loss"], late)
    assert out["waiting"] == 0.0
    print(f"creeping CAV: time loss {out['time_loss']:.1f} s (late by {late:.1f} s), waiting {out['waiting']:.1f} s")


def test_lane_cost_is_total_delay():
    # One lane: two stopped HDVs (delay 30 s, 10 s), one moving (delay 2 s), one past the line.
    t = lambda a, d=torch.float32: torch.tensor([a], dtype=d)  # noqa: E731
    st = LaneState(t([5.0, -1.0, -8.0, -60.0]), t([8.0, 0.0, 0.0, 12.0]), torch.full((1, 4), 5.0),
                   t([TYPE_HDV] * 4, torch.long), torch.ones((1, 4), dtype=torch.bool), t([1.0, 30.0, 10.0, 2.0]))
    q, n, d, _ = WorldModelPlanner._row_stats(st)
    assert (q.item(), n.item()) == (2.0, 3.0)
    veh, _, _ = upper_cost_terms(n.numpy(), d.numpy(), [], [])
    assert abs(veh - 42.0) < 1e-4                                     # 30 + 10 + 2: everyone before the line


def test_new_delay_charges_each_second_once():
    # A stopped car at the line under 10 s of red loses 10 s. "new" charges those 10 s once;
    # "accumulated" charges at every step all the delay so far: 0.5 x (0.5 + 1 + ... + 10) = 52.5.
    cfg = HACConfig()
    st = LaneState(torch.tensor([[-1.0]]), torch.zeros((1, 1)), torch.full((1, 1), 5.0),
                   torch.tensor([[TYPE_HDV]]), torch.ones((1, 1), dtype=torch.bool), torch.zeros((1, 1)))
    wm = LaneWorldModel(cfg)
    codes = torch.full((20, 1, 1), RED)
    with torch.no_grad():
        xs, vs, end = wm.rollout(st, codes, torch.zeros(codes.shape, dtype=torch.bool), torch.full((1, 1), BIG),
                                 torch.full((1, 1), 30.0))
        new = wm.new_delay(st, xs, vs, 20)[0].item()
    accumulated = sum(cfg.dt * cfg.dt * t for t in range(1, 21))
    assert abs(new - 10.0) < 1e-4 and abs(end.delay[0, 0].item() - 10.0) < 1e-4, new
    assert abs(accumulated - 52.5) < 1e-9
    print(f"10 s at a red light: new {new:.1f} s, accumulated {accumulated:.1f}")


def test_new_delay_stops_at_the_line():
    # A queued car released on green: its delay counts only while it is before the line.
    cfg = HACConfig()
    st = LaneState(torch.tensor([[-4.0]]), torch.zeros((1, 1)), torch.full((1, 1), 5.0),
                   torch.tensor([[TYPE_HDV]]), torch.ones((1, 1), dtype=torch.bool), torch.zeros((1, 1)))
    wm = LaneWorldModel(cfg)
    codes = torch.full((20, 1, 1), GREEN)
    with torch.no_grad():
        xs, vs, end = wm.rollout(st, codes, torch.zeros(codes.shape, dtype=torch.bool), torch.full((1, 1), BIG),
                                 torch.full((1, 1), 0.0))
        new = wm.new_delay(st, xs, vs, 20)[0].item()
    before = xs[1:, 0, 0] < 0
    by_hand = (cfg.dt * (1 - vs[1:, 0, 0] / cfg.v_max))[before].sum().item()
    assert xs[-1, 0, 0] > 0 and 0 < new < end.delay[0, 0].item()  # it crossed; later loss not charged
    assert abs(new - by_hand) < 1e-5, (new, by_hand)


def test_env_delay_gained():
    # SUMOEnv._delay_gained: the step's gain from SUMO's running totals, one value per step.
    env = SimpleNamespace(cfg=HACConfig(), _delay_seen={})
    gain = lambda vid, d, t: HRLIntersection._delay_gained(env, vid, d, t)  # noqa: E731
    assert gain("a", 0.3, 1.0) == 0.3                     # first seen: at most one step's worth
    assert abs(gain("a", 0.8, 1.5) - 0.5) < 1e-12         # time loss 0.3 -> 0.8
    assert abs(gain("a", 0.8, 1.5) - 0.5) < 1e-12         # same step again: same gain
    assert gain("a", 0.8, 2.0) == 0.0                     # moving at its ideal speed
    assert gain("b", 7.0, 2.0) == 0.5                     # first seen late: capped at one step
    assert gain("w", 0.5, 1.0) == 0.5 and gain("w", 1.0, 1.5) == 0.5    # waiting time: standing
    assert gain("w", 0.0, 2.0) == 0.0 and gain("w", 0.5, 2.5) == 0.5    # moved (reset), stopped again


def test_lookahead_pedestrian_wait():
    # Pedestrians wait until their crossing gets the walk: the clearance (and no more) when the
    # next phase serves them, the whole option when it does not, nothing when it already does.
    plan = plan_for("Concurrent", "permitted_right")
    me = SimpleNamespace(plan=plan, cfg=HACConfig())
    c = plan.served_crossings[0]
    k_serve = next(k for k in range(plan.n_phases) if plan.crossing_green(k, c))
    k_other = next(k for k in range(plan.n_phases) if not plan.crossing_green(k, c))
    hold, _ = plan.option_schedule(k_serve, k_serve, 10)
    serve, n_clear = plan.option_schedule(k_other, k_serve, 10)
    away, _ = plan.option_schedule(k_serve, k_other, 10)
    wait = lambda sched: WorldModelPlanner._ped_wait_seconds(me, sched, c)  # noqa: E731
    assert wait(hold) == 0.0
    assert wait(serve) == n_clear * me.cfg.dt and n_clear > 0
    assert wait(away) == len(away) * me.cfg.dt


def test_starvation_charge_per_lane():
    # Per car lane only its longest wait counts, and only past wait_grace (200 s): 0.3 waiting road
    # users' worth per second past it, at most 30 per lane. Bike lanes, road users past the line and
    # those beyond control_range are left out.
    cfg = HACConfig()
    J = 12
    lane = [0, 0, 3, 11, 12, 2, 5]                       # 12 = first bike lane
    x = [-5.0, -12.0, -40.0, -1.0, -3.0, 4.0, -250.0]    # 4.0: past the line; -250: beyond control_range
    wait = [260.0, 100.0, 150.0, 900.0, 900.0, 900.0, 900.0]
    rate, longest, lane_wait = wait_cost_rate(cfg, lane, x, wait, J)
    assert lane_wait[0] == 260.0 and lane_wait[3] == 150.0 and lane_wait[11] == 900.0
    assert lane_wait[2] == 0.0 and lane_wait[5] == 0.0 and longest == 900.0
    assert abs(rate - (0.3 * 60.0 + 30.0)) < 1e-9          # lane 0: 60 s past the grace; lane 11: capped
    assert wait_cost_rate(cfg, [], [], [], J)[:2] == (0.0, 0.0)
    assert wait_cost_rate(HACConfig(wait_slope=0.0), lane, x, wait, J)[0] == 0.0


def test_starvation_charge_leaves_normal_waits_alone():
    # Any number of road users waiting up to 200 s costs nothing extra; a whole gridlock costs at
    # most 30 per lane.
    cfg = HACConfig()
    lane = np.repeat(np.arange(12), 25)
    x = -np.tile(np.arange(1, 26) * 7.0, 12)
    assert wait_cost_rate(cfg, lane, x, np.full(lane.size, 199.0), 12)[0] == 0.0
    assert wait_cost_rate(cfg, lane, x, np.full(lane.size, 5000.0), 12)[0] == 12 * cfg.wait_cap


def test_wait_charge_in_r_upper():
    # r_upper = -scale [alpha (veh + wait) + beta ped + gamma bike + switch]: the waiting-time
    # integral sits in the vehicle share.
    cfg = HACConfig()
    stats = {k: 0.0 for k in ("upper_nonfinite_rows", "r_upper_sum", "upper_decisions", "upper_cost_veh",
                              "upper_cost_ped", "upper_cost_bike", "upper_cost_wait", "upper_cost_ped_wait",
                              "upper_switch_penalty", "upper_cbf_penalty")}
    opt = Option(k=0, schedule=[0] * 10, n_clear=0, s_upper=np.zeros(3), mask=np.ones(8),
                 veh_int=10.0, ped_int=4.0, bike_int=2.0, wait_int=6.0, ped_wait_int=3.0)
    me = SimpleNamespace(cfg=cfg, option=opt, weights=(cfg.alpha, cfg.beta, cfg.gamma_bike), stats=stats,
                         training=False, demo_rows=None, episode=0, _last_cost=(0, 0, 0), _last_wait=0.0,
                         _last_ped_wait=0.0)
    UpperDecisionMixin._finish_option(me, np.zeros(3), np.ones(8), False)
    # the pedestrian starvation charge (README Departures 17) sits in the pedestrian share
    expect = -cfg.upper_reward_scale * (cfg.alpha * 16.0 + cfg.beta * 7.0 + cfg.gamma_bike * 2.0)
    assert abs(stats["r_upper_sum"] - expect) < 1e-12 and stats["upper_cost_wait"] == 6.0
    assert stats["upper_cost_ped_wait"] == 3.0


def test_reference_driver():
    # README Departures 22: the reference driver accelerates on a free road, stands still at the
    # packed gap (s0 = d_0 = 2 m) behind a stopped leader, comes to rest d_s before a red line, slows
    # for a green predicted later (GLOSA), and the policy's correction is limited to +-residual_delta_max.
    from hrl.lower.reference import reference_accel
    from hrl.lower.sac import LowerSAC
    from hrl.lower.state import lower_dim
    cfg = HACConfig()
    f = lambda **kw: float(reference_accel(cfg, **{k: np.array([v]) for k, v in kw.items()})[0])  # noqa: E731
    base = dict(v=0.0, d_stop=100.0, has_lead=False, gap=200.0, v_lead=0.0, red_active=False, t_to_green=np.nan)
    assert abs(f(**base) - cfg.a_max) < 1e-9
    assert abs(f(**{**base, "has_lead": True, "gap": cfg.idm_s0})) < 1e-9               # packed: stays
    assert f(**{**base, "has_lead": True, "gap": cfg.idm_s0 + 1.0}) > 0.5                 # room: closes it
    assert abs(f(**{**base, "red_active": True, "d_stop": cfg.d_s})) < 1e-9             # at rest d_s before red
    assert f(**{**base, "v": 10.0, "red_active": True, "d_stop": 30.0}) < -1.0           # brakes for the red
    assert f(**{**base, "v": 10.0, "t_to_green": 20.0}) < 0 < f(**{**base, "v": 10.0})   # GLOSA slows down
    # with a green predicted, GLOSA (not the stop-line wall) handles the line, as in the world model
    near = {**base, "v": 5.0, "red_active": True, "d_stop": 6.0}
    assert f(**{**near, "t_to_green": 1.5}) > -2.0 and f(**near) < -4.0
    assert lower_dim(8, residual=True) == lower_dim(8) + 1
    sac = LowerSAC(lower_dim(8, True), HACConfig(lower_action_range="residual"))
    assert sac.action_range == "residual" and abs(sac._to_accel(np.array([1.0]))[0] - cfg.residual_delta_max) < 1e-9


def test_upper_freeze_after():
    # README Departures 21: from upper_freeze_after on, a training episode adds no upper transitions
    # (so makes no upper updates); before it, and with 0, it does.
    cfg = HACConfig(upper_freeze_after=450)
    added = []
    upper = SimpleNamespace(buffer=SimpleNamespace(add_batch=lambda **kw: added.append(kw), size=0))
    for ep, expect in ((449, 1), (450, 1), (599, 1)):
        stats = {k: 0.0 for k in ("upper_nonfinite_rows", "r_upper_sum", "upper_decisions", "upper_cost_veh",
                                  "upper_cost_ped", "upper_cost_bike", "upper_cost_wait", "upper_cost_ped_wait",
                                  "upper_switch_penalty", "upper_cbf_penalty")}
        opt = Option(k=0, schedule=[0] * 10, n_clear=0, s_upper=np.zeros(3), mask=np.ones(8))
        me = SimpleNamespace(cfg=cfg, option=opt, weights=(cfg.alpha, cfg.beta, cfg.gamma_bike), stats=stats,
                             training=True, demo_rows=None, episode=ep, _last_cost=(0, 0, 0), _last_wait=0.0,
                             _last_ped_wait=0.0, upper=upper, decisions=0)
        n0 = len(added)
        UpperDecisionMixin._finish_option(me, np.zeros(3), np.ones(8), False)
        assert len(added) - n0 == (1 if ep < 450 else 0), ep
    assert HACConfig().upper_freeze_after == 0 and HACConfig().episodes == 600     # default: both levels learn


def test_ped_wait_charge():
    # README Departures 17: per served crossing min(slope * max(0, W_m - grace), cap); nothing
    # within the grace, the cap past it; crossings not served are not charged; slope 0 = off.
    from hrl.upper.reward import ped_wait_cost_rate
    cfg = HACConfig()
    served = ["c1", "c2", "c3"]
    assert ped_wait_cost_rate(cfg, {"c1": 199.0, "c2": 0.0}, served) == (0.0, 199.0)
    rate, w = ped_wait_cost_rate(cfg, {"c1": 250.0, "c2": 5000.0, "c9": 5000.0}, served)
    assert abs(rate - (cfg.ped_wait_slope * 50.0 + cfg.ped_wait_cap)) < 1e-9 and w == 5000.0
    assert ped_wait_cost_rate(HACConfig(ped_wait_slope=0.0), {"c1": 5000.0}, served)[0] == 0.0
    # planner: a crossing green in the option's phase is served (0); others wait the option longer
    me = SimpleNamespace(cfg=cfg, plan=SimpleNamespace(crossing_green=lambda k, c: c == "c1"))
    adv = WorldModelPlanner._advance_ped_wait(me, {"c1": 300.0, "c2": 300.0, "c3": 0.0}, 4, [0] * 10)
    assert adv == {"c1": 0.0, "c2": 305.0, "c3": 0.0}


def test_legacy_config():
    # A saved run config without the fields added on 5 Dec 2026 loads as it was trained (all off);
    # a partial override file gets the current defaults (README Departures 16-18).
    import json
    import tempfile
    from hac_config import LEGACY_DEFAULTS, load_config
    full = HACConfig().to_dict()
    for k in LEGACY_DEFAULTS:
        full.pop(k)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "config.json")
        with open(p, "w") as f:
            json.dump(full, f)
        old = load_config(p)
        assert (old.ped_demand_end, old.ped_wait_slope, old.upper_state_ped_wait, old.wm_leader_type) == (0.0, 0.0, False, False)
        assert (old.bike_demand_end, old.count_junction_cyclists) == (0.0, False)
        with open(p, "w") as f:
            json.dump({"episodes": 20}, f)
        part = load_config(p)
        assert part.episodes == 20 and part.wm_leader_type and part.ped_wait_slope == 0.3
    new = HACConfig()
    assert new.ped_demand_end == 700.0 and new.upper_state_ped_wait
    assert new.bike_demand_end == 700.0 and new.count_junction_cyclists


def test_standstill_excess():
    # Standing at a red: room past d_0 behind the leader, or past stand_line_gap before the line,
    # beyond stand_tol, is charged; none in a tight queue, at the line, moving, with right-of-way.
    cfg = HACConfig()
    ex = lambda **k: float(standstill_excess(cfg, **{n: np.array([v]) for n, v in k.items()})[0])  # noqa: E731
    base = dict(gated=False, v_next=0.0, has_lead_next=True, d_stop_next=12.0)
    assert ex(**base, gap_next=2.0) == 0.0                                   # tight queue (SUMO's 2 m)
    assert abs(ex(**base, gap_next=4.7) - (4.7 - 2.0 - 0.5)) < 1e-12        # the 2nd car's gap
    assert ex(gated=False, v_next=0.0, has_lead_next=False, gap_next=np.inf, d_stop_next=1.0) == 0.0   # at the line
    assert abs(ex(gated=False, v_next=0.0, has_lead_next=False, gap_next=np.inf, d_stop_next=5.0) - 3.5) < 1e-12
    assert ex(gated=False, v_next=0.0, has_lead_next=True, gap_next=9.0, d_stop_next=2.0) == 0.5  # line is nearer
    assert ex(gated=False, v_next=0.0, has_lead_next=False, gap_next=np.inf, d_stop_next=80.0) == cfg.stand_cap
    assert ex(**{**base, "v_next": 0.5}, gap_next=6.0) == 0.0                # moving: never charged
    assert ex(**{**base, "gated": True}, gap_next=6.0) == 0.0                # green: never charged
    assert ex(gated=False, v_next=0.0, has_lead_next=False, gap_next=np.inf, d_stop_next=-3.0) == 0.0  # crossed


def test_standstill_term_in_lower_reward():
    cfg = HACConfig()
    one = lambda x, t=float: np.array([x], dtype=t)  # noqa: E731
    kw = dict(is_ev=one(False, bool), v=one(0.0), a=one(0.0), dist=one(0.0), gated=one(False, bool),
              a_raw=one(0.0), a_star=one(0.0), gap_next=one(4.7), v_next=one(0.0), has_lead_next=one(True, bool))
    r0, p0 = lower_step_reward(cfg, **kw)                                    # no d_stop_next: not charged
    r1, p1 = lower_step_reward(cfg, **kw, d_stop_next=one(12.0))
    assert p0["standstill"][0] == 0.0
    assert abs(p1["standstill"][0] - cfg.w_stand * cfg.dt * 2.2) < 1e-12
    assert abs((r0 - r1)[0] - p1["standstill"][0]) < 1e-12
    r2, p2 = lower_step_reward(HACConfig(w_stand=0.0), **kw, d_stop_next=one(12.0))
    assert p2["standstill"][0] == 0.0 and r2[0] == r0[0]


def test_lookahead_predicts_the_starvation_charge():
    # The lookahead's option cost includes the starvation charge from the predicted lane waits: a
    # lane past wait_grace that stays red keeps charging; one the option serves stops at its first
    # green step; an empty lane never charges.
    plan = plan_for("Concurrent", "permitted_right")
    cfg = HACConfig()
    me = object.__new__(WorldModelPlanner)      # the planner's methods, without a controller around it
    me.plan, me.cfg = plan, cfg
    J = len(plan.lane_ids)
    k_srv = 4
    lane = int(np.flatnonzero(plan.A[k_srv])[0])                 # a lane phase 4 serves
    k_red = next(k for k in range(plan.n_phases) if not plan.A[k, lane])
    w = np.zeros(J)
    w[lane] = 250.0
    stay, _ = plan.option_schedule(k_red, k_red, 10)             # the lane stays red
    serve, _ = plan.option_schedule(k_red, k_srv, 10)            # clearance (red for the lane), then green
    links = plan.lane_links[plan.lane_ids[lane]]
    first_green = next(p for p, idx in enumerate(serve) if any(plan.all_states[idx][l] in "Gg" for l in links))

    def expect(n):
        return sum(min(cfg.wait_slope * (250.0 + (p + 1) * cfg.dt - cfg.wait_grace), cfg.wait_cap)
                   for p in range(n)) * cfg.dt
    assert abs(me._predicted_wait_charge(w, stay) - expect(len(stay))) < 1e-9
    assert abs(me._predicted_wait_charge(w, serve) - expect(first_green)) < 1e-9
    assert 0 < first_green < len(serve) and expect(first_green) < expect(len(serve))
    assert me._predicted_wait_charge(np.zeros(J), stay) == 0.0
    w_end = me._advance_lane_wait(w, k_red, stay)
    assert w_end[lane] == 250.0 + len(stay) * cfg.dt and (np.delete(w_end, lane) == 0).all()
    assert me._advance_lane_wait(w, k_srv, serve)[lane] == 0.0


def test_closing_pay():
    # Without right-of-way and below v_close, the metres towards the packed position (d_0 behind the
    # leader, stand_line_gap before the line) are paid w_close each; not past it, not at speed, not on green.
    cfg = HACConfig()
    one = lambda x, t=float: np.array([x], dtype=t)  # noqa: E731
    room = packed_room(cfg, gap=one(6.7), has_lead=one(True, bool), d_stop=one(30.0))[0]
    assert abs(room - 4.7) < 1e-12                                            # 6.7 m gap - d_0
    assert packed_room(cfg, gap=one(np.inf), has_lead=one(False, bool), d_stop=one(5.0))[0] == 4.0   # line - 1 m
    assert packed_room(cfg, gap=one(1.5), has_lead=one(True, bool), d_stop=one(9.0))[0] == 0.0
    cm = lambda **k: float(closing_metres(cfg, **{n: one(v, bool if n == "gated" else float) for n, v in k.items()})[0])  # noqa: E731
    assert cm(gated=False, v=0.5, dist=0.3, room=4.7) == 0.3
    assert cm(gated=False, v=0.5, dist=6.0, room=4.7) == 4.7                 # not past the packed position
    assert cm(gated=False, v=cfg.v_close + 0.1, dist=1.0, room=4.7) == 0.0  # at speed: not paid
    assert cm(gated=True, v=0.5, dist=1.0, room=4.7) == 0.0                 # with right-of-way: the distance term
    kw = dict(is_ev=one(True, bool), v=one(0.5), a=one(0.5), dist=one(0.3), gated=one(False, bool), a_raw=one(0.5),
              a_star=one(0.5), gap_next=one(6.0), v_next=one(0.75), has_lead_next=one(True, bool))
    r0, p0 = lower_step_reward(cfg, **kw)
    r1, p1 = lower_step_reward(cfg, **kw, room=one(4.7))
    assert p0["closing"][0] == 0.0 and abs(p1["closing"][0] - cfg.w_close * 0.3) < 1e-12
    assert abs((r1 - r0)[0] - p1["closing"][0]) < 1e-12
    assert lower_step_reward(HACConfig(w_close=0.0), **kw, room=one(4.7))[1]["closing"][0] == 0.0


def test_halt_charge():
    # README Departures 25: w_halt once when a CAV halts on its own command with > halt_room of room;
    # free at the packed position, while moving, while already standing, or when SUMO forced the halt.
    from hrl.lower.reward import halt_short
    cfg = HACConfig()
    kw = dict(gated=np.array([False] * 6), has_lead_next=np.array([False, True, False, False, False, False]),
              gap_next=np.array([np.nan, 2.5, np.nan, np.nan, np.nan, np.nan]),
              d_stop_next=np.array([11.4, 30.0, 1.5, 11.4, 11.4, 11.4]))
    v = np.array([0.3, 0.3, 0.3, 0.05, 0.3, 2.0])
    a = np.array([-1.0, -1.0, -1.0, -1.0, -1.0, 0.0])        # last: commanded 2 m/s, SUMO stopped it
    v_next = np.array([0.0, 0.0, 0.0, 0.0, 0.5, 0.0])
    h = halt_short(cfg, v=v, a_star=a, v_next=v_next, **kw)
    assert h.tolist() == [1, 0, 0, 0, 0, 0]       # WE_16-like halt 11.4 m short; packed behind leader;
    assert halt_short(cfg, v=v[:1], a_star=a[:1], v_next=v_next[:1], gated=np.array([True]),   # at the line;
                      has_lead_next=np.array([False]), gap_next=np.array([np.nan]),           # standing;
                      d_stop_next=np.array([1.5]))[0] == 1                                     # moving; SUMO's
    r, parts = lower_step_reward(cfg, is_ev=np.array([True]), v=np.array([0.3]), a=np.array([-1.0]),
                                 dist=np.array([0.1]), gated=np.array([False]), a_raw=np.array([-1.0]),
                                 a_star=np.array([-1.0]), gap_next=np.array([np.nan]), v_next=np.array([0.0]),
                                 has_lead_next=np.array([False]), d_stop_next=np.array([11.4]))
    assert parts["halt"][0] == cfg.w_halt == 5.0
    cfg.w_halt = 0.0
    _, parts0 = lower_step_reward(cfg, is_ev=np.array([True]), v=np.array([0.3]), a=np.array([-1.0]),
                                  dist=np.array([0.1]), gated=np.array([False]), a_raw=np.array([-1.0]),
                                  a_star=np.array([-1.0]), gap_next=np.array([np.nan]), v_next=np.array([0.0]),
                                  has_lead_next=np.array([False]), d_stop_next=np.array([11.4]))
    assert parts0["halt"][0] == 0.0


def test_phase_demand():
    # README Departures 24: per phase, the road users it would release, summed over its green links.
    from hrl.upper.state import PHASE_DEMAND_FEATURES, phase_demand, phase_green_links, upper_dim, upper_obs
    cfg = HACConfig()
    plan = plan_for("Concurrent", "permitted_right")
    G = phase_green_links(plan)
    assert not G[:, 0].any() and not G[:, 14].any()           # cyclists' right turns: green in every phase
    l_car = int(np.flatnonzero(G[0] & G[1] & ~G[2])[0])       # a link of phase 0 and 1, not 2
    l_bike = 15                                               # south bike through
    out = phase_demand(cfg, plan, link=[l_car, l_car, l_bike, 0, -1], v=[0.0, 5.0, 0.0, 0.0, 0.0],
                       bike=[False, False, True, True, False], ped_counts={plan.crossing_ids[0]: 3},
                       lane_wait=np.arange(len(plan.lane_ids), dtype=float), ped_wait={plan.crossing_ids[0]: 400.0},
                       extra_bikes=[(l_bike, 0.0), (l_bike, 3.0)])
    assert out.shape == (plan.n_phases, PHASE_DEMAND_FEATURES)
    assert out[0, 0] == out[1, 0] == 1 and out[2, 0] == 0 and out[0, 1] == 1     # halting / moving car
    assert np.array_equal(out[:, 2], 2 * G[:, l_bike])                           # bike + halting junction cyclist
    assert np.array_equal(out[:, 3], 3 * plan.B[:, 0])
    k_ped = int(np.flatnonzero(plan.B[:, 0])[0])
    assert out[k_ped, 4] == 400.0
    s = upper_obs(cfg, plan, phase_k=0, g_elapsed=5.0, q=np.zeros(12), n=np.zeros(12), d=np.zeros(12),
                  v=np.zeros(12), ped_counts={}, ped_delays={}, t_ped_elapsed=0.0, bike_q=np.zeros(8),
                  bike_n=np.zeros(8), bike_d=np.zeros(8), phase_dem=out)
    assert len(s) == upper_dim(cfg, plan)
    print("test_phase_demand: ok")


def test_gap_out():
    # README Departures 26: holding an emptied phase is illegal while someone waits at red.
    from hrl.upper.masking import PhaseTracker, gap_out_state
    from hrl.upper.state import phase_green_links
    from hac_config import LEGACY_DEFAULTS
    assert HACConfig().gap_out == 3.0 and LEGACY_DEFAULTS["gap_out"] == 0.0
    cfg = HACConfig()
    plan = plan_for("Concurrent", "permitted_right")
    G = phase_green_links(plan)
    l_in = int(np.flatnonzero(G[1])[0])                          # a link phase 1 serves
    l_out = int(np.flatnonzero(G[4] & ~G[1])[0])                 # a link phase 4 serves, phase 1 does not
    kw = dict(ped_counts={})
    # a car standing at red for phase 4, nobody on phase 1's links: not served, waiting
    assert gap_out_state(cfg, plan, 1, link=[l_out], dist=[5.0], v=[0.0], **kw) == (False, True)
    # a car 30 m from the line on a phase-1 link counts as served; at 60 m it does not
    assert gap_out_state(cfg, plan, 1, link=[l_out, l_in], dist=[5.0, 30.0], v=[0.0, 12.0], **kw) == (True, True)
    assert gap_out_state(cfg, plan, 1, link=[l_out, l_in], dist=[5.0, 60.0], v=[0.0, 12.0], **kw) == (False, True)
    # the car at red still moving: no one waits
    assert gap_out_state(cfg, plan, 1, link=[l_out], dist=[50.0], v=[8.0], **kw) == (False, False)
    # a pedestrian waiting for a crossing phase 1 serves / does not serve
    c1 = next(c for c in plan.crossing_ids if G[1, plan.crossing_link[c]])
    c_red = next(c for c in plan.crossing_ids if G[:, plan.crossing_link[c]].any() and not G[1, plan.crossing_link[c]])
    assert gap_out_state(cfg, plan, 1, link=[], dist=[], v=[], ped_counts={c1: 2}) == (True, False)
    assert gap_out_state(cfg, plan, 1, link=[], dist=[], v=[], ped_counts={c_red: 1}) == (False, True)
    # tracker: forced hold first, then the gap-out removes the current phase
    tr = PhaseTracker(cfg, plan)
    tr.begin_green(1, {})
    tr.advance(2.0, True)
    tr.gap_block = True
    assert tr.mask()[1] == 1 and tr.mask().sum() == 1          # min green 5 s still holds
    tr.advance(4.0, True)
    assert tr.mask()[1] == 0 and tr.mask().sum() == plan.n_phases - 1
    tr.note_service(0.5, False); tr.note_service(0.5, False)
    assert tr.empty_s == 1.0
    tr.note_service(0.5, True)
    assert tr.empty_s == 0.0
    tr.note_service(1.0, False)
    tr.begin_green(4, {})
    assert tr.empty_s == 0.0                                    # a new phase restarts the timer
    print("test_gap_out: ok")


def test_wait_priority():
    # README Departures 27: built-up delay / 60 per second, as the MPC's f_delay; state n_j d_j / 600.
    from hrl.upper.reward import wait_priority_rate
    from hrl.upper.state import upper_dim, upper_obs
    from hac_config import LEGACY_DEFAULTS
    cfg = HACConfig()
    assert cfg.wait_priority == 60.0 and cfg.upper_state_wait_sum
    assert LEGACY_DEFAULTS["wait_priority"] == 0.0 and LEGACY_DEFAULTS["upper_state_wait_sum"] is False
    n, d = np.zeros(12), np.zeros(12)
    n[2], d[2] = 3, 40.0                    # 3 cars, 40 s built-up delay each
    n[7], d[7] = 1, 120.0
    assert abs(wait_priority_rate(cfg, n, d) - (120.0 + 120.0) / 60.0) < 1e-9
    cfg_off = HACConfig(); cfg_off.wait_priority = 0.0
    assert wait_priority_rate(cfg_off, n, d) == 0.0
    plan = plan_for("Concurrent", "permitted_right")
    s = upper_obs(cfg, plan, phase_k=0, g_elapsed=5.0, q=np.zeros(12), n=n, d=d, v=np.zeros(12), ped_counts={},
                  ped_delays={}, t_ped_elapsed=0.0, bike_q=np.zeros(8), bike_n=np.zeros(8), bike_d=np.zeros(8))
    assert len(s) == upper_dim(cfg, plan)
    tail = s[-15:-3]                        # the 3 preference weights come last (Departures 29)
    assert abs(tail[2] - 0.2) < 1e-6 and abs(tail[7] - 0.2) < 1e-6 and tail.sum() - 0.4 < 1e-6
    assert np.allclose(s[-3:], [1 / 3, 1 / 3, 1 / 3])
    print("test_wait_priority: ok")


def test_preference_conditioning():
    """README Departures 29: weight sampling, r_upper split into weighted terms + fixed rest, relabelling
    in the SAC update, starvation charges outside the shares, legacy configs unchanged."""
    import torch
    from hrl.upper.reward import sample_pref_weights, upper_reward, upper_reward_parts
    from hrl.upper.sac import UpperSAC
    from hac_config import LEGACY_DEFAULTS
    cfg = HACConfig()
    assert cfg.preference_conditioned and cfg.pref_relabel and cfg.upper_charges_outside
    assert LEGACY_DEFAULTS["pref_relabel"] is False and LEGACY_DEFAULTS["upper_charges_outside"] is False
    assert LEGACY_DEFAULTS["pref_sampling"] == "dirichlet"
    np.random.seed(0)
    w = sample_pref_weights(cfg, 20000)
    assert np.allclose(w.sum(1), 1.0) and (w >= 0).all()
    assert abs(w[:, 0].min() - 1 / 3) < 0.01 and abs(w[:, 0].max() - 0.8) < 0.01
    split = w[:, 1] / (w[:, 1] + w[:, 2])
    assert split.min() >= 0.2 - 1e-9 and split.max() <= 0.8 + 1e-9
    # r_upper from its parts: charges outside at 1/3, priority in the vehicle share
    terms = dict(veh=10.0, ped=4.0, bike=2.0, starv=6.0, prio=3.0, ped_wait=1.5, switch=0.0, corr2=0.0)
    c, fixed = upper_reward_parts(cfg, **terms)
    wts = (0.6, 0.3, 0.1)
    want = -cfg.upper_reward_scale * (0.6 * 13.0 + 0.3 * 4.0 + 0.1 * 2.0 + (6.0 + 1.5) / 3)
    assert abs(upper_reward(cfg, wts, c, fixed) - want) < 1e-9
    legacy = HACConfig(); legacy.upper_charges_outside = False          # before 11 Dec 2026
    c, fixed = upper_reward_parts(legacy, **terms)
    want = -cfg.upper_reward_scale * (0.6 * (10.0 + 6.0 + 3.0) + 0.3 * (4.0 + 1.5) + 0.1 * 2.0)
    assert abs(upper_reward(legacy, wts, c, fixed) - want) < 1e-9
    # at equal shares both forms charge the starvation terms alike
    eq = (1 / 3, 1 / 3, 1 / 3)
    assert abs(upper_reward(cfg, eq, *upper_reward_parts(cfg, **terms))
               - upper_reward(legacy, eq, *upper_reward_parts(legacy, **terms))) < 1e-9
    # relabelling: the update rewrites the weights in s and s2 and recomputes r from the stored parts
    sac = UpperSAC(6, 3, cfg)
    assert sac.relabel and "c" in sac.buffer.data and "r_fixed" in sac.buffer.data
    seen = {}
    orig = sac.q1.forward
    def spy(x):
        seen.setdefault("s", x.detach().clone())
        return orig(x)
    sac.q1.forward = spy
    s0 = np.array([[0.5, 0.1, 0.2, 0.9, 0.05, 0.05]] * 4, np.float32)
    sac.buffer.add_batch(s=s0, a=[0, 1, 2, 0], r=[-1.0] * 4, s2=s0, done=[0.0] * 4, duration=[10.0] * 4,
                         mask=np.ones((4, 3)), mask2=np.ones((4, 3)), c=np.ones((4, 3)), r_fixed=[-0.1] * 4)
    sac.update(64)
    got = seen["s"][:, -3:].numpy()
    assert np.allclose(got.sum(1), 1.0) and not np.allclose(got, s0[0, -3:])
    assert np.allclose(seen["s"][:, :3].numpy(), s0[0, :3])
    print("test_preference_conditioning: ok")


def test_warm_start():
    """train.py --init-from (README Departures 29): a checkpoint without the preference weights starts a
    preference-conditioned run; the padded upper networks give the checkpoint's outputs for any weights."""
    import tempfile
    import torch
    from hrl.runner import build_agents, save_checkpoint, warm_start
    old = HACConfig(); old.preference_conditioned = False; old.torch_threads = 1
    new = HACConfig(); new.torch_threads = 1
    plan, lo0, up0, wm0 = build_agents(old)
    _, lo1, up1, wm1 = build_agents(new)
    with tempfile.TemporaryDirectory() as d:
        path = d + "/ck.pt"
        save_checkpoint(path, lo0, up0, wm0, old, 7, scenario=plan.scenario.name)
        ck = warm_start(path, lo1, up1, wm1, plan.scenario.name)
    assert ck["upper_new_inputs"] == 3 and up1.actor[0].in_features == up0.actor[0].in_features + 3
    s = torch.rand(32, up0.actor[0].in_features)
    with torch.no_grad():
        for w in ([1 / 3] * 3, [0.8, 0.1, 0.1]):
            s1 = torch.cat([s, torch.tensor(w).repeat(32, 1)], 1)
            assert torch.allclose(up0.actor(s), up1.actor(s1)) and torch.allclose(up0.q1(s), up1.q1(s1))
        x = torch.rand(8, lo0.actor[0].in_features)
        assert torch.equal(lo0.actor(x), lo1.actor(x))
    print("test_warm_start: ok")


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"{name}: ok")
