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
from hrl.lower.reward import red_distance_credit  # noqa: E402
from hrl.upper.reward import upper_cost_terms  # noqa: E402
from hrl.upper.signal_plan import GREEN, RED  # noqa: E402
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


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"{name}: ok")
