"""Stand-alone checks of the sampled training demand (hrl/env/demand.py), no SUMO run.
Run: python tests/test_demand.py"""
import os
import re
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hrl  # noqa: E402,F401  (sys.path setup)
from hac_config import HACConfig  # noqa: E402
from hrl.env.demand import (APPROACHES, BIKE_TOTAL_PER_GAMMA, DIAG_WALKS, MOVES, PED_TOTAL_PER_GAMMA,  # noqa: E402
                            SIDE_PATHS, profile, sample_demand, total_cap, uniform_demand, write_routes)
from hrl.runner import _cell, episode_demand, episode_traffic, eval_demand, make_paras  # noqa: E402

REPO_HEADER = """<routes>
    <vType id="cars" accel="3" decel="5" sigma="1" length="5" minGap="2" maxSpeed="13"/>
    <vType id="bike" vClass="bicycle"/>
    <route id="WE" edges="2_1 1_4"/>
</routes>
"""


def test_cells_are_stratified():
    for start in (0, 27, 54):
        cells = {_cell((0, 0), i) for i in range(start, start + 27)}
        assert len(cells) == 27
    cfg = HACConfig()
    a = [episode_demand(cfg, "train", ep)[2].info for ep in range(3)]
    b = [episode_demand(cfg, "train", ep)[2].info for ep in range(3)]
    assert a == b                                           # reproducible from base_seed
    assert eval_demand(cfg, 0)[1].info == eval_demand(HACConfig().update({"base_seed": 7}), 0)[1].info


def test_levels_and_totals():
    cfg = HACConfig()
    rng = np.random.default_rng(3)
    for cell in [(0, 0, 0), (1, 2, 0), (2, 2, 2)]:
        d = sample_demand(cfg, rng, cell)
        lo, hi = cfg.demand_veh_peak
        step = (hi - lo) / 3
        assert lo + cell[0] * step - 1e-6 <= d.info["veh_peak"] <= lo + (cell[0] + 1) * step + 1e-6
        # The busiest approach's peak (over the intervals) is the drawn level.
        peak = max(max(sum(d.cars[r][i] for r in MOVES[a].values()) for i in range(cfg.demand_intervals))
                   for a in APPROACHES)
        assert abs(peak - d.info["veh_busiest"]) < 0.2, (peak, d.info)
        assert d.info["veh_capped"] or d.info["veh_busiest"] == d.info["veh_peak"]
        # Pedestrian and cyclist totals at their peaks are at most the drawn level's total rate.
        ped_peak = sum(max(v) for v in d.peds.values())
        assert ped_peak <= PED_TOTAL_PER_GAMMA * (d.info["ped_gamma"] + 5e-5)     # info is rounded to 4 decimals
        bike_peak = sum(max(v) for v in d.bikes.values())
        assert bike_peak <= BIKE_TOTAL_PER_GAMMA * (d.info["bike_gamma"] + 5e-5)
        for a in APPROACHES:
            through = d.cars[MOVES[a]["through"]][0]
            assert through >= 0 and 0 <= d.through_shared[a] <= cfg.demand_through_shared_max
        # The four approaches' peaks stay under the load-dependent cap.
        peaks = sum(max(sum(d.cars[r][i] for r in MOVES[a].values()) for i in range(cfg.demand_intervals))
                    for a in APPROACHES)
        assert peaks <= total_cap(cfg, d.info["ped_gamma"], d.info["bike_gamma"]) + 0.5, (peaks, d.info)
    assert total_cap(cfg, 0.045, 0.02) == 3200 and total_cap(cfg, 0.085, 0.035) == 2400
    assert total_cap(cfg, 0.005, 0.005) == 3200


def test_symmetric_is_symmetric():
    cfg = HACConfig()
    rng = np.random.default_rng(5)
    seen = 0
    for _ in range(60):
        d = sample_demand(cfg, rng, (1, 1, 1))
        if d.info["veh_pattern"] == "symmetric":
            seen += 1
            for kind in ("through", "left", "right"):
                rows = np.array([d.cars[MOVES[a][kind]] for a in APPROACHES])
                assert np.allclose(rows, rows[0]), kind              # every approach, every interval
        if d.info["ped_pattern"] == "symmetric":
            rows = np.array(list(d.peds.values())[:8])                # the 8 side walks
            assert np.allclose(rows, rows[0])
    assert seen > 0


def test_profiles():
    n = 6
    assert np.allclose(profile("flat", 0.5, n), 1)
    r = profile("rising", 0.5, n)
    assert r[0] == 0.5 and r[-1] == 1 and np.all(np.diff(r) > 0)
    for shape in ("flat", "rising", "falling", "peak"):
        f = profile(shape, 0.4, n)
        assert abs(f.max() - 1) < 1e-12, shape                   # every shape reaches its peak
        assert f.min() >= 0.4 - 1e-12
    assert np.allclose(profile("peak", 0.4, n), [0.4, 0.7, 1, 1, 0.7, 0.4])


def test_route_file():
    cfg = HACConfig()
    d = uniform_demand(cfg, 600.0, 0.04, 0.02, left=0.2, right=0.2, through_shared=0.3)
    paras = {"random_seed": 1, "simulation_duration": 900, "penetration": 0.5, "ratio_ev": 0.5}
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "r.rou.xml")
        with open(path, "w") as f:
            f.write(REPO_HEADER)
        cav, hdv, ev = write_routes(d, paras, path)
        text = open(path).read()
    assert '<vType id="cars"' in text and '<route id="WE"' in text          # the repo's header kept
    times = [float(m) for m in re.findall(r'(?:depart|begin)="([0-9.]+)"', text)]
    assert times == sorted(times)                                        # SUMO reads in time order
    cars = re.findall(r'<vehicle id="([A-Z]{2})_\d+"[^>]*departLane="(\d)"', text)
    lanes = {(r, int(l)) for r, l in cars}
    assert ("WE", 3) in lanes and ("WE", 4) in lanes and ("WN", 5) in lanes and ("WS", 3) in lanes
    assert not any(l == 3 for r, l in cars if r == "WN")
    n_cars = len(cars)
    assert abs(n_cars - 4 * 600 * 900 / 3600) < 4 * np.sqrt(600), n_cars       # Poisson-like count
    assert cav["all"] | hdv["all"] == {m.split('"')[1] for m in re.findall(r'<vehicle id="[^"]+"', text)}
    assert ev["cav_ev"] | ev["cav_ice"] == cav["all"]
    assert all("bike" in m for m in re.findall(r'<flow id="([^"]+)"', text))
    assert not any("bike" in v for v in cav["all"] | hdv["all"])
    for (start, end), path_edges in SIDE_PATHS.items():
        assert f'edges="{path_edges}"' in text
    for start, end in DIAG_WALKS:
        assert f'from="{start}" to="{end}"' in text


def test_strip_ssm():
    # cfg.train_ssm = False: the repo generator's SSM device parameters go, nothing else changes.
    from hrl.env.sumo_env import strip_ssm
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                           "environment", "sumo_routes_generator.py")) as f:
        gen = f.read()
    params = re.findall(r'<param key="(?:has\.ssm\.device|device\.ssm\.[a-z]+)"[^>]*/>', gen)
    assert len(params) >= 2
    text = '<vType id="cars" accel="2.6">\n    ' + "\n    ".join(params) + '\n</vType>\n<vehicle id="WE_0"/>\n'
    out = strip_ssm(text)
    assert "ssm" not in out and '<vType id="cars" accel="2.6">' in out and '<vehicle id="WE_0"/>' in out
    assert strip_ssm(out) == out


def test_train_traffic_mix():
    # Every train_repo_every-th training episode has the repo's asymmetric traffic, volumes scaled in
    # train_repo_veh_scale, rotated 0-3 approaches: rotation 0 = the repo generator (demand None, a
    # scale), 1-3 = repo_like_demand; the other episodes are the sampled ones, unchanged; Stage 0 never mixes.
    cfg = HACConfig(train_mix="repo")
    n = cfg.train_repo_every
    eps = [episode_traffic(cfg, "train", ep) for ep in range(60 * n)]
    rot = []
    for ep, (ped, bike, demand, scale) in enumerate(eps):
        if ep % n == n - 1:
            assert ped in cfg.ped_demand_levels
            if demand is None:
                rot.append(0)
                assert cfg.train_repo_veh_scale[0] <= scale <= cfg.train_repo_veh_scale[1]
            else:
                assert scale is None and demand.info["cell"].startswith("repo_rot")
                rot.append(int(demand.info["cell"][-1]))
        else:
            assert scale is None and demand.info == episode_demand(cfg, "train", ep)[2].info
    assert set(rot) == {0, 1, 2, 3}                                      # every orientation is trained
    again = [episode_traffic(cfg, "train", ep) for ep in range(60 * n)]
    assert [(e[3], e[2].info if e[2] is not None else None) for e in eps] == \
           [(e[3], e[2].info if e[2] is not None else None) for e in again]
    assert all(episode_traffic(cfg, "stage0", ep)[3] is None for ep in range(3 * n))
    assert all(episode_traffic(HACConfig(train_mix="repo", train_repo_every=0), "train", ep)[3] is None for ep in range(3 * n))
    assert all(episode_traffic(HACConfig(train_mix="repo", train_repo_rotate=False), "train", ep)[2] is None
               for ep in range(n - 1, 30 * n, n))
    base, scaled = make_paras(cfg, 1, 0.04), make_paras(cfg, 1, 0.04, veh_scale=1.25)
    for k in ("vol_we_main", "vol_ns_main"):
        assert np.allclose(np.array(scaled["depart_rate"][k]), 1.25 * np.array(base["depart_rate"][k]))


def test_repo_like_demand_rotations():
    # Rotation 0 reproduces the repo generator's car rates (heavy through W and S; W and N turns at
    # ratio x the heavy rate, S and E at ratio x the light one, a linear ramp low -> high); each
    # rotation moves every role one approach on, so each approach is the heavy-through-heavy-turn one once.
    from hrl.env.demand import MOVES, repo_like_demand
    cfg = HACConfig()
    low, high, ratio, s = 400.0, 600.0, 1 / 6, 1.2
    p = make_paras(cfg, 1, 0.04, veh_scale=s)
    d0 = repo_like_demand(cfg, 0, s, 0.04, 0.02, low, high, ratio)
    rate = {"WE": p["depart_rate"]["vol_we_main"], "EW": p["depart_rate"]["vol_ew_main"],
            "NS": p["depart_rate"]["vol_ns_main"], "SN": p["depart_rate"]["vol_sn_main"]}
    for r in ("WE", "EW", "NS", "SN"):
        assert np.allclose(d0.cars[r], rate[r])
    for r, src in (("WN", "WE"), ("WS", "WE"), ("NE", "WE"), ("NW", "WE"), ("ES", "EW"), ("EN", "EW"), ("SW", "EW"), ("SE", "EW")):
        assert np.allclose(d0.cars[r], np.array(rate[src]) * ratio)
    heavy_both = []
    for k in range(4):
        d = repo_like_demand(cfg, k, s, 0.04, 0.02, low, high, ratio)
        peak = {a: (d.cars[MOVES[a]["through"]][-1], d.cars[MOVES[a]["left"]][-1]) for a in "WSEN"}
        heavy_both.append([a for a, (t, l) in peak.items() if t > 0.9 * high * s and l > 0.9 * ratio * high * s])
    assert heavy_both == [["W"], ["S"], ["E"], ["N"]]


def test_skewed_mix():
    # Default mix (train_mix "skewed"): every train_repo_every-th training episode is skewed_demand: one
    # busy approach or two busy neighbours, each with a heavy through and a heavy left, the others quiet;
    # its single-approach phase then saves >= 15% of the busy axis's green, while the repo traffic gives
    # 9% (W-E) and 0% (S-N). Every approach is busy in some episodes; the sampled episodes are unchanged;
    # the same episode gives the same traffic; "repo" is still reachable; a wrong name is refused.
    from hrl.env.demand import AXES, MOVES, repo_like_demand, single_approach_gain
    cfg = HACConfig()
    assert cfg.train_mix == "skewed" and cfg.episodes == 450
    g = single_approach_gain(repo_like_demand(cfg, 0, 1.0, 0.04, 0.02, 400.0, 600.0, 1 / 6))
    assert abs(g["WE"] - 0.091) < 0.005 and abs(g["SN"]) < 1e-9
    n = cfg.train_repo_every
    busy_seen, kinds = set(), set()
    for ep in range(150 * n):
        ped, bike, d, scale = episode_traffic(cfg, "train", ep)
        if ep % n != n - 1:
            assert scale is None and d.info == episode_demand(cfg, "train", ep)[2].info
            continue
        assert scale is None and ped in cfg.ped_demand_levels and d.info["cell"].startswith("skew")
        busy = d.info["cell"].split("_")[1]
        kinds.add(len(busy))
        busy_seen |= set(busy)
        if len(busy) == 2:                                   # neighbours: one on each axis
            assert [busy[0] in ax for ax in AXES] != [busy[1] in ax for ax in AXES]
        k = int(np.argmax(np.sum([d.cars[MOVES[a]["through"]] for a in "WSEN"], axis=0)))
        t = max(d.cars[MOVES[a]["through"]][k] for a in busy)
        l = max(d.cars[MOVES[a]["left"]][k] for a in busy)
        for q in set("WSEN") - set(busy):                    # quiet: <= 25% of a busy approach's rates
            assert d.cars[MOVES[q]["through"]][k] <= 0.25 * t + 1e-6 and d.cars[MOVES[q]["left"]][k] <= 0.25 * l + 1e-6
        for a in busy:
            ax = next("".join(x) for x in AXES if a in x)
            assert d.info["single_gain"][ax] >= 0.15, (ep, d.info)
    assert busy_seen == set("WSEN") and kinds == {1, 2}
    assert episode_traffic(cfg, "train", n - 1)[2].info == episode_traffic(cfg, "train", n - 1)[2].info
    try:
        episode_traffic(HACConfig(train_mix="nope"), "train", n - 1)
        raise AssertionError("a wrong train_mix must be refused")
    except ValueError:
        pass


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"{name}: ok")
