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
                              "upper_cost_ped", "upper_cost_bike", "upper_cost_wait", "upper_switch_penalty",
                              "upper_cbf_penalty")}
    opt = Option(k=0, schedule=[0] * 10, n_clear=0, s_upper=np.zeros(3), mask=np.ones(8),
                 veh_int=10.0, ped_int=4.0, bike_int=2.0, wait_int=6.0)
    me = SimpleNamespace(cfg=cfg, option=opt, weights=(cfg.alpha, cfg.beta, cfg.gamma_bike), stats=stats,
                         training=False, demo_rows=None, episode=0, _last_cost=(0, 0, 0), _last_wait=0.0)
    UpperDecisionMixin._finish_option(me, np.zeros(3), np.ones(8), False)
    expect = -cfg.upper_reward_scale * (cfg.alpha * 16.0 + cfg.beta * 4.0 + cfg.gamma_bike * 2.0)
    assert abs(stats["r_upper_sum"] - expect) < 1e-12 and stats["upper_cost_wait"] == 6.0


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


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"{name}: ok")
