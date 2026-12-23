"""Stand-alone checks of the bike network set-up (no SUMO run, no GAMS).

Signal timelines of every set-up against the repo's apply_control_commands timings, the
cyclist backbone of the world model (M2SVCC Eq. 1-2), and the state sizes.
Run: python tests/test_bike_setup.py"""
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hrl  # noqa: E402,F401  (sys.path setup)
from configs.set_parameters import set_parameters  # noqa: E402
from environment.sumo_network_reader import SumoNetworkReader  # noqa: E402
from hac_config import HACConfig  # noqa: E402
from hrl.common.scenario import Scenario  # noqa: E402
from hrl.lower.state import lower_dim  # noqa: E402
from hrl.upper.signal_plan import SignalPlan  # noqa: E402
from hrl.upper.state import upper_dim  # noqa: E402
from hrl.world_model.rollout import BIG, TYPE_BIKE, LaneState, LaneWorldModel  # noqa: E402

SETUPS = [("Exclusive", ""), ("Concurrent", "permitted_right"), ("Concurrent", "protected_right"),
          ("Concurrent", "LPI"), ("Concurrent", "delayed_turn")]


def paras_for(phasing, sub):
    """set_parameters with another set-up: its timing rules (set_parameters derives them from ped_phasing)."""
    p = set_parameters("single_intersection", "asymmetric")
    p["ped_phasing"], p["ped_subsetting"] = phasing, sub or p["ped_subsetting"]
    if phasing == "Concurrent":
        p["yellow_time"], p["all_red_time"], p["ped_FDW"] = 3, 2, 5
        p["ped_LPI"] = 5 if sub in ("LPI", "delayed_turn") else 0
    else:
        p["yellow_time"], p["all_red_time"], p["ped_FDW"], p["ped_LPI"] = 3, 0, 0, 0
    return p


def plan_for(phasing, sub):
    p = paras_for(phasing, sub)
    return SignalPlan(SumoNetworkReader(p).read(), Scenario.from_paras(p))


def runs(schedule):
    out = []
    for i in schedule:
        if out and out[-1][0] == i:
            out[-1][1] += 1
        else:
            out.append([i, 1])
    return [(i, n * 0.5) for i, n in out]


def test_timelines():
    for phasing, sub in SETUPS:
        plan = plan_for(phasing, sub)
        assert len(plan.lane_ids) == 12 and len(plan.bike_lane_ids) == 8
        if phasing == "Exclusive":
            assert plan.n_phases == 9 and plan.served_crossings == plan.crossing_ids
            assert runs(plan.option_schedule(0, 4, 10)[0]) == [(9, 3.0), (4, 5.0)]        # yellow 3 s, no all-red
            assert runs(plan.option_schedule(8, 0, 10)[0]) == [(17, 20.0), (0, 5.0)]       # 20 s all-red after all-walk
            assert plan.ped_hold_seconds(8, 26.0) == 6.0                                   # G_p less the 20 s
            assert plan.C[8].all()                                                         # all-walk serves every bike lane
        else:
            assert plan.n_phases == 8 and len(plan.served_crossings) == 4
            lpi = [(31, 5.0)] if sub in ("LPI", "delayed_turn") else []
            # phase 0 serves crossings: flashing don't-walk 5 s, yellow 3 s, all-red 2 s
            assert runs(plan.option_schedule(0, 4, 10)[0]) == [(18, 5.0), (9, 3.0), (17, 2.0)] + lpi + [(4, 5.0)]
            # phase 3 (left turns) serves none: yellow and all-red only
            assert runs(plan.option_schedule(3, 4, 10)[0]) == [(12, 3.0), (17, 2.0)] + lpi + [(4, 5.0)]
            assert plan.option_schedule(4, 3, 10)[0][-10:] == [3] * 10                      # no head start for phase 3
            assert plan.ped_hold_seconds(0, 25.0) == 15.0                                  # G_p less FDW + yellow + all-red
        assert plan.option_schedule(2, 2, 10) == ([2] * 10, 0)
    print("ok  test_timelines")


def test_bike_backbone():
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    T = 60
    # Row 0: a lone cyclist far from the line on green -> reaches v_max, never more.
    # Row 1: a cyclist approaching a red line at 4 m/s -> stops before it.
    x = torch.tensor([[-150.0], [-30.0]])
    v = torch.tensor([[0.0], [4.0]])
    st = LaneState(x, v, torch.full((2, 1), 1.6), torch.full((2, 1), TYPE_BIKE), torch.ones(2, 1, dtype=torch.bool),
                   torch.zeros(2, 1))
    codes = torch.tensor([[[0], [2]]] * T)                       # GREEN for row 0, RED for row 1
    ya = torch.zeros((T, 2, 1), dtype=torch.bool)
    xs, vs, end = wm.rollout(st, codes, ya, torch.full((2, 1), BIG), torch.full((2, 1), BIG), use_glosa=False)
    assert abs(float(vs[-1, 0, 0]) - cfg.bike_v_max) < 1e-4 and float(vs.max()) <= cfg.bike_v_max + 1e-6
    accel = (vs[1:] - vs[:-1]) / cfg.dt
    assert float(accel.max()) <= cfg.bike_a_max + 1e-5 and float(accel.min()) >= -cfg.bike_b_max - 1e-5
    assert float(end.x[1, 0]) <= 0.0 and float(end.v[1, 0]) < 0.1
    print(f"ok  test_bike_backbone (free cyclist {float(vs[-1, 0, 0]):.2f} m/s, stopped "
          f"{-float(end.x[1, 0]):.2f} m before the red line)")


def test_state_sizes():
    cfg = HACConfig()
    exc, con = plan_for("Exclusive", ""), plan_for("Concurrent", "delayed_turn")
    # phase one-hot + g_elapsed + 4 x 12 car lanes + 2 x served crossings + t_ped + 3 x 8 bike lanes
    # + 12 car lanes' longest waits + served crossings' longest waits (README Departures 10, 17)
    # + 5 per-phase demand sums per phase (Departures 24) + 12 car lanes' built-up delay (Departures 27)
    # + the 3 preference weights (Departures 29)
    assert upper_dim(cfg, exc) == 9 + 1 + 48 + 12 + 1 + 24 + 12 + 6 + 5 * 9 + 12 + 3
    assert upper_dim(cfg, con) == 8 + 1 + 48 + 8 + 1 + 24 + 12 + 4 + 5 * 8 + 12 + 3
    cfg.preference_conditioned = False       # the S_upper of before 11 Dec 2026
    assert upper_dim(cfg, con) == 8 + 1 + 48 + 8 + 1 + 24 + 12 + 4 + 5 * 8 + 12
    cfg.upper_state_wait_sum = False         # the S_upper of before 9 Dec 2026
    assert upper_dim(cfg, con) == 8 + 1 + 48 + 8 + 1 + 24 + 12 + 4 + 5 * 8
    cfg.upper_state_phase_demand = False     # the S_upper of before 7 Dec 2026
    assert upper_dim(cfg, con) == 8 + 1 + 48 + 8 + 1 + 24 + 12 + 4
    cfg.upper_state_ped_wait = False         # the S_upper of before 5 Dec 2026
    assert upper_dim(cfg, con) == 8 + 1 + 48 + 8 + 1 + 24 + 12
    assert lower_dim(exc.n_phases) == 20 and lower_dim(con.n_phases) == 19
    print("ok  test_state_sizes")


if __name__ == "__main__":
    test_timelines()
    test_bike_backbone()
    test_state_sizes()
