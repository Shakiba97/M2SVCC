"""Stand-alone checks of the lane rollout (no SUMO). Run: python tests/test_world_model.py"""
import os
import sys
from types import SimpleNamespace

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hac_config import HACConfig  # noqa: E402
from hrl.upper.signal_plan import GREEN, RED, YELLOW  # noqa: E402
from hrl.world_model.data import ModelBuffer  # noqa: E402
from hrl.world_model.planner import WorldModelPlanner  # noqa: E402
from hrl.world_model.rollout import BIG, STOP_HOLD, TYPE_CAV, TYPE_HDV, LaneState, LaneWorldModel  # noqa: E402
from hrl.world_model.training import unrolled_loss  # noqa: E402

# Signal links 0 (through) and 1 (permitted turn onto the exit leg of crossing "c"); crossing link 2.
YIELD_PLAN = dict(link_conflict_crossing={1: "c"}, link_via_length={1: 12.0}, crossing_link={"c": 2})


def make_lane(xs, vs, types):
    n = len(xs)
    t = lambda a, d=torch.float32: torch.tensor([a], dtype=d)  # noqa: E731
    return LaneState(t(xs), t(vs), torch.full((1, n), 5.0), t(types, torch.long),
                     torch.ones((1, n), dtype=torch.bool), torch.zeros((1, n)))


def test_red_then_green_discharge():
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    st = make_lane([-20.0, -40.0, -60.0, -80.0], [13.0] * 4, [TYPE_HDV] * 4)
    T_red, T_green = 40, 40
    codes = torch.tensor([RED] * T_red + [GREEN] * T_green).view(-1, 1, 1).expand(-1, 1, 4)
    ya = torch.zeros(codes.shape, dtype=torch.bool)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, ya, torch.full((1, 4), BIG), torch.full((1, 4), BIG), use_glosa=False)
    front_at_red_end = xs[T_red, 0, 0].item()
    assert -cfg.idm_s0 - 1.0 <= front_at_red_end <= 0.0, front_at_red_end
    gaps = xs[:, 0, :-1] - 5.0 - xs[:, 0, 1:]
    assert gaps.min().item() >= -1e-4, "road users overlapped"
    crossed = (xs[-1, 0] >= 0).sum().item()
    print(f"queue held {-front_at_red_end:.2f} m before the line on red; {crossed}/4 crossed after 20 s of green; "
          f"min gap {gaps.min().item():.2f} m")
    assert crossed >= 3


def test_glosa_coasts_on_red():
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    st = make_lane([-150.0], [13.0], [TYPE_CAV])
    codes = torch.tensor([RED] * 30 + [GREEN] * 30).view(-1, 1, 1)
    ya = torch.zeros(codes.shape, dtype=torch.bool)
    green_start = torch.full((1, 1), 15.0)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, ya, torch.full((1, 1), BIG), green_start, use_glosa=True)
        xs2, vs2, _ = wm.rollout(st, codes, ya, torch.full((1, 1), BIG), green_start, use_glosa=False)
    print(f"CAV speed when green starts: GLOSA {vs[30, 0, 0]:.2f} m/s vs IDM-only {vs2[30, 0, 0]:.2f} m/s")
    assert vs[30, 0, 0] > vs2[30, 0, 0] + 1.0, "GLOSA reference should arrive moving instead of stopping"


def test_backstop_holds_on_red():
    """The stop-line backstop stops a road user just short of the line and keeps it there until
    green (it used to put it on the line at its speed, which counted as crossed next step)."""
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    no_yield = torch.full((1, 1), BIG)
    # GLOSA reference too close and too fast to arrive with green: 30 m out at 13 m/s, green in 8 s.
    st = make_lane([-30.0], [13.0], [TYPE_CAV])
    T = 16
    codes = torch.tensor([RED] * T + [GREEN] * 10).view(-1, 1, 1)
    ya = torch.zeros(codes.shape, dtype=torch.bool)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, ya, no_yield, torch.full((1, 1), T * cfg.dt), use_glosa=True)
    assert xs[:T + 1].max().item() < 0, f"GLOSA reference reached the line on red: {xs[:T + 1].max():.3f}"
    assert xs[-1, 0, 0].item() > 0, "the reference should cross once green starts"
    # An HDV that cannot stop in time is held as well, not let through after one step.
    st = make_lane([-3.0], [10.0], [TYPE_HDV])
    codes = torch.full((6, 1, 1), RED)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, torch.zeros(codes.shape, dtype=torch.bool), no_yield, no_yield,
                               use_glosa=False)
    assert torch.allclose(xs[1:, 0, 0], torch.full((6,), -STOP_HOLD)) and vs[1:].abs().max().item() == 0.0
    print(f"backstop: GLOSA reference and a late HDV both held {STOP_HOLD} m before the line until green")


def test_yellow_decided_once():
    """The yellow decision is kept, as safety/cbf.py red_activation keeps it for the CAVs."""
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    no_yield = torch.full((1, 1), BIG)
    # 20 m out at 13 m/s when the yellow starts: it can stop (19.3 m needed), so it is held. GLOSA
    # brakes gently and comes too close to stop mid-yellow; it must stay held, not be let through.
    st = make_lane([-20.0], [13.0], [TYPE_CAV])
    T = 20
    codes = torch.tensor([YELLOW] * 6 + [RED] * (T - 6) + [GREEN] * 10).view(-1, 1, 1)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, torch.zeros(codes.shape, dtype=torch.bool), no_yield,
                               torch.full((1, 1), T * cfg.dt), use_glosa=True)
        cap = wm.red_distance(st, xs, vs, codes, T)
    assert xs[:T + 1].max().item() < 0, f"reference drove through its yellow: {xs[:T + 1].max():.2f}"
    assert xs[-1, 0, 0].item() > 0, "the reference should cross once green starts"
    assert abs(cap.item() - (xs[T, 0, 0] - xs[0, 0, 0]).item()) < 1e-4, "red_distance should count every held step"
    # 8 m out at 13 m/s when the yellow starts: it cannot stop, so it is committed and goes on
    # through the red that follows (before, red stopped it dead at the line).
    st = make_lane([-8.0], [13.0], [TYPE_HDV])
    codes = torch.tensor([YELLOW] + [RED] * 5).view(-1, 1, 1)
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, codes, torch.zeros(codes.shape, dtype=torch.bool), no_yield, no_yield,
                               use_glosa=False)
    assert xs[-1, 0, 0].item() > 0 and vs.min().item() > 10.0, "a committed road user should drive on"
    print(f"yellow: held from 20 m at 13 m/s (red meters {cap.item():.1f}); committed from 8 m drives on")


def test_gradients_reach_residuals():
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    st = make_lane([-10.0, -30.0], [5.0, 8.0], [TYPE_HDV, TYPE_HDV])
    codes = torch.full((10, 1, 2), GREEN)
    ya = torch.zeros(codes.shape, dtype=torch.bool)
    xs, vs, _ = wm.rollout(st, codes, ya, torch.full((1, 2), BIG), torch.full((1, 2), BIG), use_glosa=False)
    xs[-1].sum().backward()
    g = sum(p.grad.abs().sum().item() for p in wm.res_hdv.parameters() if p.grad is not None)
    assert g > 0, "no gradient reached the HDV residual"
    print("gradients reach the HDV residual through the 10-step rollout")


def test_residual_sees_regime():
    """A follower queued behind a real leader differs between red and green only in the regime flag."""
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    st = make_lane([-10.0, -17.0], [0.0, 0.0], [TYPE_HDV] * 2)   # follower 2 m behind a stopped leader
    no_yield, yield_x = torch.zeros((1, 2), dtype=torch.bool), torch.full((1, 2), BIG)
    f = {}
    for name, code in (("red", RED), ("green", GREEN)):
        red = wm.red_regime(st, torch.full((1, 2), code))
        gap, v_l, has_l, virt = wm._leaders(st, red, no_yield, yield_x)
        f[name] = wm.features(st, gap, v_l, has_l, virt, red, cfg.idm_v0)[0, 1]
    differing = (f["red"] != f["green"]).nonzero().flatten().tolist()
    assert differing == [6], f"follower features should differ only in the regime flag, got {differing}"
    torch.manual_seed(0)
    torch.nn.init.normal_(wm.res_hdv.net[-1].weight)
    with torch.no_grad():
        r_red, r_green = wm.res_hdv(f["red"]).item(), wm.res_hdv(f["green"]).item()
    assert r_red != r_green
    print(f"queued follower: residual {r_red:+.3f} m/s^2 on red vs {r_green:+.3f} on green (random last layer)")


def test_training_windows_use_planner_yield_rule():
    """B_model windows rebuild the planner's yield points: same rule, same inputs, same stops."""
    states = ["Ggr", "GgG", "GgG", "yyG", "rrG", "rrr"]
    plan = SimpleNamespace(all_states=states, **YIELD_PLAN)
    buf = ModelBuffer(plan=plan)
    buf.start_episode()
    for s in states:     # a crossed road user ahead, the turner 5 m before the line, a through vehicle behind
        buf.add_frame(["ahead", "turn", "thru"], [0] * 3, [3.0, -5.0, -15.0], [5.0] * 3, [5.0] * 3, [TYPE_HDV] * 3,
                      [GREEN] * 3, [0.0] * 3, link=[1, 1, 0], state=s, peds={"c": 2})
    K = len(states) - 1
    ya, yx = buf.build_batch([(0, 0, 0)], K)[5:]
    links = np.array([[-1, 1, 0]])        # past the line: no link, as planner._lane_batch
    ya_p, yx_p = WorldModelPlanner._yield(SimpleNamespace(plan=plan), list(range(K)), links, {"c": 2})
    assert torch.equal(ya, ya_p) and torch.equal(yx, yx_p)
    assert ya[:, 0, 1].tolist() == [False, True, True, False, False], ya[:, 0, 1]   # walk on and own link green
    assert yx[0, 1].item() == 12.0 and not ya[:, 0, 0].any() and not ya[:, 0, 2].any()
    for f in buf.episodes[0]:
        f["peds"] = {"c": 0}
    assert not buf.build_batch([(0, 0, 0)], K)[5].any(), "no waiting pedestrians: no yield point"
    for f in buf.episodes[0]:
        del f["link"], f["state"], f["peds"]
    assert not buf.build_batch([(0, 0, 0)], K)[5].any(), "frames logged without yield data: no yield point"
    print("training windows and the planner give the same yield points")


def test_unrolled_loss_applies_yield_points():
    """A turner that stops for pedestrians is explained by the backbone once training applies yield points."""
    cfg = HACConfig()
    wm = LaneWorldModel(cfg)
    K = 30
    st = make_lane([-10.0], [10.0], [TYPE_HDV])
    with torch.no_grad():
        xs, vs, _ = wm.rollout(st, torch.full((K, 1, 1), GREEN), torch.ones((K, 1, 1), dtype=torch.bool),
                               torch.full((1, 1), 12.0), torch.full((1, 1), BIG), use_glosa=False)
    buf = ModelBuffer(plan=SimpleNamespace(all_states=[], **YIELD_PLAN))
    buf.start_episode()
    for k in range(K + 1):     # the "logged" trajectory: it stops at the yield point
        buf.add_frame(["turn"], [0], [xs[k, 0, 0].item()], [vs[k, 0, 0].item()], [5.0], [TYPE_HDV], [GREEN], [0.0],
                      link=[1], state="GgG", peds={"c": 3})
    with torch.no_grad():
        with_yield = unrolled_loss(wm, buf, [(0, 0, 0)], K, cfg.wm_lambda_v).item()
        buf.plan = None
        without = unrolled_loss(wm, buf, [(0, 0, 0)], K, cfg.wm_lambda_v).item()
    print(f"backbone K-step loss on a yielding turner: {with_yield:.2e} with yield points, {without:.1f} without")
    assert with_yield < 1e-6 and without > 10.0


if __name__ == "__main__":
    test_red_then_green_discharge()
    test_glosa_coasts_on_red()
    test_backstop_holds_on_red()
    test_yellow_decided_once()
    test_gradients_reach_residuals()
    test_residual_sees_regime()
    test_training_windows_use_planner_yield_rule()
    test_unrolled_loss_applies_yield_points()
    print("all world-model tests passed")
