"""The dual-ring actuated baseline (hrl/env/baseline.py DualRingActuated, README Departures 28):
its ring groups read off the HAC phases, lanes / crossings / second stages mapped to them, and the
overlap change states.   python tests/test_baseline.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_bike_setup import plan_for  # noqa: E402
from hac_config import HACConfig  # noqa: E402
from hrl.env.baseline import DualRingActuated  # noqa: E402


def test_dualring_groups():
    plan = plan_for("Concurrent", "permitted_right")
    dr = DualRingActuated(plan, HACConfig())
    names = {dr.group_name(g): sorted(x["links"]) for g, x in enumerate(dr.groups)}
    # N approach links 0-6, E 7-13, S 14-20, W 21-27; crossings c0 28 (N leg), c2 30 (E), c4 32 (S), c5 33 (W)
    assert names == {"NS-r1-left": [20], "NS-r1-thru": [1, 2, 3, 4, 5, 33],         # S left | N through + W-leg walk
                     "NS-r2-left": [6], "NS-r2-thru": [15, 16, 17, 18, 19, 30],     # N left | S through + E-leg walk
                     "EW-r1-left": [13], "EW-r1-thru": [22, 23, 24, 25, 26, 32],    # E left | W through + S-leg walk
                     "EW-r2-left": [27], "EW-r2-thru": [8, 9, 10, 11, 12, 28]}, names  # W left | E through + N-leg walk
    assert sorted(dr.always) == [0, 7, 14, 21]                    # cyclist right turns, green in every phase
    assert dr.stage_of == [{(0, 0): 3, (0, 1): 2, (1, 0): 1, (1, 1): 0}, {(0, 0): 7, (0, 1): 6, (1, 0): 5, (1, 1): 4}]
    assert set(dr.lane_group) == set(plan.road_lane_ids)          # every car and bike lane feeds one group
    assert {c: dr.group_name(g) for c, g in dr.crossing_group.items()} == {
        ":1_c0": "EW-r2-thru", ":1_c2": "NS-r2-thru", ":1_c4": "EW-r1-thru", ":1_c5": "NS-r1-thru"}
    assert {l: dr.group_name(g) for l, g in dr.second_stage_group.items()} == {
        1: "NS-r1-thru", 8: "EW-r2-thru", 15: "NS-r2-thru", 22: "EW-r1-thru"}
    assert dr.overlap and dr.walk_clearance == [10.0] * 8


def test_dualring_overlap_states_are_safe():
    """A ring moving from its left to its through: the yellow / red states keep only greens of the phase
    being left, and the next phase adds only links compatible with every link still green or yellow."""
    plan = plan_for("Concurrent", "permitted_right")
    dr = DualRingActuated(plan, HACConfig())
    greens = [{i for i, c in enumerate(s) if c in "Gg"} for s in plan.green_states]

    def compatible(a, b):
        return any(a in g and b in g for g in greens)

    for s in (0, 1):
        for p_old in ((0, 0), (0, 1), (1, 0)):
            for p_new in ((1, 0), (0, 1), (1, 1)):
                if any(n < o for n, o in zip(p_new, p_old)) or p_new == p_old:
                    continue                                       # rings only move forward
                k_old, k_new = dr.stage_of[s][p_old], dr.stage_of[s][p_new]
                ending = set().union(*(dr.groups[dr.ring_groups[s][r][0]]["links"]
                                       for r in (0, 1) if p_old[r] == 0 and p_new[r] == 1))
                x = plan.green_states[k_old]
                yel = "".join("y" if i in ending else c for i, c in enumerate(x))
                still = {i for i, c in enumerate(yel) if c in "Gg"}
                assert still <= greens[k_old] and not (still & ending)
                for a in greens[k_new] - greens[k_old]:            # starting links vs links still green
                    assert all(compatible(a, b) for b in still), (s, p_old, p_new, a)


def test_dualring_refuses_other_setups():
    for sub in ("protected_right", "delayed_turn"):
        try:
            DualRingActuated(plan_for("Concurrent", sub), HACConfig())
        except ValueError:
            continue
        raise AssertionError(f"{sub}: expected ValueError")
    assert not DualRingActuated(plan_for("Concurrent", "LPI"), HACConfig()).overlap


def test_maxpressure_pressure():
    """Pressure per movement: a halting car / cyclist / waiting pedestrian adds its weight to exactly the
    phases giving its link green; the always-green cyclist right turns add nothing; moving road users
    add nothing; junction cyclists count at their second-stage link."""
    import numpy as np
    from hrl.env.baseline import MaxPressure
    from hrl.upper.state import phase_green_links
    plan = plan_for("Concurrent", "permitted_right")
    cfg = HACConfig()
    cfg.alpha, cfg.beta, cfg.gamma_bike = 0.5, 0.3, 0.2
    mp = MaxPressure(plan, cfg, lam_ped=1.0, lam_bike=1.0)
    G = phase_green_links(plan)
    assert not G[:, [0, 7, 14, 21]].any()                       # cyclist right turns: green in every phase
    P = plan.n_phases
    car = mp.link_load([25], [0.0], [False], {})                # W through car, halting
    assert np.allclose(mp.pressures(car), 0.5 * G[:, 25])
    assert np.allclose(mp.pressures(mp.link_load([25], [3.0], [False], {})), 0)      # moving: no queue
    bike = mp.link_load([1], [0.0], [True], {})                 # N bike through (lane 5_1_1, with link 0)
    assert np.allclose(mp.pressures(bike), 0.2 * G[:, 1]) and G[:, 1].any() and not G[:, 1].all()
    assert np.allclose(mp.pressures(mp.link_load([0], [0.0], [True], {})), 0)        # right turn: nothing
    jc = mp.link_load([], [], [], {}, extra_bikes=[(15, 0.0), (8, 2.0)])              # one halting, one riding
    assert np.allclose(mp.pressures(jc), 0.2 * G[:, 15])
    c = ":1_c5"                                                  # W-leg crossing, with the N through
    ped = mp.link_load([], [], [], {c: 2})
    assert np.allclose(mp.pressures(ped), 0.6 * G[:, plan.crossing_link[c]])
    assert mp.pressures(ped)[0] > 0 and mp.pressures(ped)[1] > 0 and mp.pressures(ped)[4] == 0
    mp2 = MaxPressure(plan, cfg, lam_ped=0.5, lam_bike=0.25)    # PQ-MP lambda scaling
    assert np.allclose(mp2.pressures(mp2.link_load([1], [0.0], [True], {c: 2})),
                       0.2 * 0.25 * G[:, 1] + 0.3 * 0.5 * 2 * G[:, plan.crossing_link[c]])
    assert mp.pressures(np.zeros(mp.n_links)).shape == (P,)


def test_maxpressure_choice_and_guard():
    import numpy as np
    from hrl.env.baseline import MaxPressure
    plan = plan_for("Concurrent", "permitted_right")
    mp = MaxPressure(plan, HACConfig(), guard=80.0)
    P = plan.n_phases
    mp.tracker.k = 2
    p = np.array([1.0, 3.0, 3.0, 0.0, 2.0, 0.0, 0.0, 0.0])
    ones = np.ones(P)
    assert mp.choose(p, ones) == 2                         # tie: the current phase
    mp.tracker.k = 0
    assert mp.choose(p, ones) == 1                         # tie without the current phase: lowest index
    m = ones.copy()
    m[1] = m[2] = 0
    assert mp.choose(p, m) == 4                            # masked phases are never chosen
    assert mp.choose(np.zeros(P), ones) == 0               # nobody waiting: rest in the current phase
    # guard: the longest wait past 80 s decides which phases may run, whatever their pressure
    lw = mp.link_waits([25, 6, 0], [-10.0, -10.0, -10.0], [79.0, 0.0, 500.0], {})
    assert mp.guard_column(lw) is None                     # below the guard; the right turn (link 0) ignored
    lw = mp.link_waits([25, 6], [-10.0, -10.0], [90.0, 120.0], {})
    col = mp.guard_column(lw)
    assert np.array_equal(col, mp.G[:, 6])                 # the longest wait wins (N left)
    assert mp.guard_column(mp.link_waits([6], [-250.0], [500.0], {})) is None     # beyond control_range
    lw = mp.link_waits([25, 6], [-10.0, -10.0], [90.0, 120.0], {":1_c5": 200.0})
    assert np.array_equal(mp.guard_column(lw), mp.G[:, plan.crossing_link[":1_c5"]])
    k = mp.choose(p, ones, col)
    assert col[k] and p[k] == p[col > 0].max()
    m = ones - col                                         # no serving phase legal: the mask alone decides
    assert mp.choose(p, m, col) == int(np.flatnonzero(m)[np.argmax(p[m > 0])])
    assert MaxPressure(plan, HACConfig(), guard=0).guard_column(lw) is None


def test_sumo_program_signal_options():
    """The repo's actuated program read as options (README Departures 31): greens hold one window; a change
    gives the rest of its clearance and the next green of the fixed order 0 -> 3 -> 4 -> 7."""
    from hrl.env.baseline import SumoProgramSignal
    plan = plan_for("Concurrent", "permitted_right")
    src = SumoProgramSignal(plan, HACConfig())
    assert [k for k in src.green_k if k is not None] == [0, 3, 4, 7]
    assert src.steps == [66, 10, 6, 4, 66, 6, 4, 66, 10, 6, 4, 66, 6, 4]        # 0.5 s steps
    k, sched, n_clear = src.option_at(0, 30, 10)                               # through green N-S: hold
    assert (k, sched, n_clear) == (0, [0] * 10, 0)
    k, sched, n_clear = src.option_at(1, 4, 10)                                # 2 s into the flashing don't-walk
    assert k == 3 and n_clear == 6 + 6 + 4 and sched[n_clear:] == [3] * 10
    assert sched[:6] == [src.hac_idx[1]] * 6 and src.hac_idx[1] == plan.fdw_index[0]
    assert sched[6:12] == [plan.yellow_index[0]] * 6 and sched[12:16] == [plan.all_red_index] * 4
    k, sched, n_clear = src.option_at(13, 0, 10)                               # all-red after the E-W left: wraps
    assert k == 0 and n_clear == 4


def test_push_button_program():
    """README Departures 32: each through green starts in its no-walk variant (crossings red, 10 s minimum,
    straight to yellow); walk variants keep the 20 s minimum and the flashing don't-walk; the order and the
    other phases are unchanged."""
    import xml.etree.ElementTree as ET
    from hrl.env.baseline import ActuatedPushButton, push_button_program
    plan = plan_for("Concurrent", "permitted_right")
    add = open(plan.scenario.config_file("actuated", "additional-files")).read()
    text, info = push_button_program(add, plan)
    ph = [p for p in next(ET.fromstring(text).iter("tlLogic")) if p.tag == "phase"]
    orig = [p for p in next(ET.fromstring(add).iter("tlLogic")) if p.tag == "phase"]
    assert len(ph) == 14 + 6 and all(ph[k].get("state") == orig[k].get("state") for k in range(14))
    assert info["walk"] == {0: [30, 33], 7: [28, 32]}
    for i, before, fdw, yellow in ((0, 13, 1, 2), (7, 6, 8, 9)):
        d = ph[info["default"][i]]
        assert ph[before].get("next") == str(info["default"][i])            # the green starts without a walk
        assert all(d.get("state")[lk] == "r" for lk in info["walk"][i])
        assert d.get("minDur") == "10" and d.get("next") == str(yellow) and d.get("maxDur") == "45"
        cars = [k for k in range(28) if orig[i].get("state")[k] in "Gg"]
        for S, idx in ((S, idx) for (g, S), idx in info["variant"].items() if g == i and S):
            st = ph[idx].get("state")
            assert all(st[k] == orig[i].get("state")[k] for k in cars)       # car links untouched
            assert {lk for lk in info["walk"][i] if st[lk] == "G"} == set(S)
            if idx != i:
                assert ph[idx].get("minDur") == "20" and ph[idx].get("next") == str(fdw)
    pb = ActuatedPushButton(plan, info)
    c_of = {lk: c for c, lk in plan.crossing_link.items()}
    assert pb.choose(0, {}) is None
    assert pb.choose(0, {c_of[33]: 2}) == info["variant"][(0, frozenset([33]))]
    assert pb.choose(0, {c_of[30]: 1, c_of[33]: 4}) == 0                     # both called: the original green
    assert pb.counts == {"pb_greens": 3, "pb_no_walk": 1, "pb_partial_walk": 1, "pb_full_walk": 1}


def test_sumo_program_signal_push_button():
    """The CAV layer under the push-button program (README Departures 31-32): variants count as their green, and
    options follow the program's next links (the all-red before a through green leads to its no-walk variant)."""
    import os
    import tempfile
    from hrl.env.baseline import SumoProgramSignal, push_button_program
    plan = plan_for("Concurrent", "permitted_right")
    text, info = push_button_program(open(plan.scenario.config_file("actuated", "additional-files")).read(), plan)
    with tempfile.NamedTemporaryFile("w", suffix=".add.xml", delete=False) as fh:
        fh.write(text)
    try:
        src = SumoProgramSignal(plan, HACConfig(), add_file=fh.name, pb_info=info)
    finally:
        os.unlink(fh.name)
    d0, d7 = info["default"][0], info["default"][7]
    assert src.green_k[d0] == 0 and src.green_k[d7] == 4
    assert all(src.green_k[idx] == src.green_k[i] for (i, _), idx in info["variant"].items())
    assert src.next_of[13] == d0 and src.next_of[6] == d7 and src.next_of[d0] == 2
    k, sched, n_clear = src.option_at(13, 0, 10)          # all-red after the E-W left: the N-S green comes next
    assert k == 0 and n_clear == 4 and sched[n_clear:] == [src.hac_idx[d0]] * 10
    k, sched, n_clear = src.option_at(d0, 6, 10)          # in the no-walk N-S green: hold
    assert k == 0 and n_clear == 0
    k, sched, n_clear = src.option_at(2, 0, 10)           # its yellow (no flashing don't-walk): the N-S left next
    assert k == 3 and n_clear == 6 + 4


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(name, "ok")
